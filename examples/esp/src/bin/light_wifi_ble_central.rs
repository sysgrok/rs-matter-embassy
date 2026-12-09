//! An example utilizing the `MatterStack` struct over `EmbassyWifiNetwork`, with BLE and network
//! work of the application next to Matter.
//!
//! - The application builds the `trouble-host` BLE stack on the BLE controller, and scans for BLE
//!   advertisements with its central role, e.g. those of sensors. Matter commissions over the same
//!   BLE stack, with a `TroubleBtpGattService` which it gets in a `PreexistingWifiRadio`.
//! - The user task of the Matter stack gets the `embassy-net` interface of the operational network
//!   with `NetStack::run_native`, and broadcasts how many advertisements the scan saw over UDP.
//!   Its socket fits in the four UDP sockets of `embassy-net`, besides the two of Matter; an
//!   application with more raises `XARXA_UDP_SOCKET_COUNT`.
//!
//! The example implements a fictitious Light device (an On-Off Matter cluster).
#![no_std]
#![no_main]
#![recursion_limit = "256"]

use core::cell::Cell;
use core::future::pending;
use core::net::{Ipv4Addr, SocketAddr};
use core::pin::pin;

use bt_hci::controller::ExternalController;
use bt_hci::param::LeAdvReportsIter;

use embassy_executor::Spawner;

use esp_alloc::heap_allocator;
use esp_backtrace as _;
use esp_hal::ram;
use esp_hal::timer::timg::TimerGroup;

use esp_radio::ble::controller::BleConnector;
use esp_radio::wifi::{ControllerConfig, Interface};

use log::{info, warn};

use static_cell::ConstStaticCell;

use trouble_host::prelude::{DefaultPacketPool, EventHandler, HostResources, ScanConfig, Scanner};

use rs_matter_embassy::ble::{TroubleBtpGattService, TroubleBtpGattServiceContext};
use rs_matter_embassy::enet::net::iface::Iface;
use rs_matter_embassy::enet::net::udp::UdpSocket;
use rs_matter_embassy::enet::net::wire::ListenSocketAddr;
use rs_matter_embassy::enet::net::StaticPool;
use rs_matter_embassy::enet::{EnetLegacyDriver, EnetStackId};
use rs_matter_embassy::stack::wireless::BTP_BUMP_SIZE;

use rs_matter_embassy::matter::crypto::{default_crypto, Crypto};
use rs_matter_embassy::matter::dm::clusters::app::on_off::test::TestOnOffDeviceLogic;
use rs_matter_embassy::matter::dm::clusters::app::on_off::{self, OnOffHooks};
use rs_matter_embassy::matter::dm::clusters::desc::{self, ClusterHandler as _};
use rs_matter_embassy::matter::dm::clusters::gen_diag::NetifDiag;
use rs_matter_embassy::matter::dm::devices::test::{
    DAC_PRIVKEY, TEST_DEV_ATT, TEST_DEV_COMM, TEST_DEV_DET,
};
use rs_matter_embassy::matter::dm::devices::DEV_TYPE_ON_OFF_LIGHT;
use rs_matter_embassy::matter::dm::endpoints::ROOT_ENDPOINT_ID;
use rs_matter_embassy::matter::dm::networks::NetChangeNotif;
use rs_matter_embassy::matter::dm::{Async, Dataver, EmptyHandler, Endpoint, Node};
use rs_matter_embassy::matter::error::Error;
use rs_matter_embassy::matter::persist::{DummyKvBlobStore, VENDOR_KEYS_START};
use rs_matter_embassy::matter::utils::futures::{select3, Coalesce};
use rs_matter_embassy::matter::utils::init::InitMaybeUninit;
use rs_matter_embassy::matter::utils::sync::blocking::Mutex;
use rs_matter_embassy::matter::utils::timers::{Duration, Timer};
use rs_matter_embassy::matter::{clusters, devices};
use rs_matter_embassy::rand::reseeding_csprng;
use rs_matter_embassy::stack::net::{NativeTask, NetStack};
use rs_matter_embassy::stack::{MatterStack, UserTask};
use rs_matter_embassy::wifi::esp::EspWifiController;
use rs_matter_embassy::wireless::esp::create_wifi_controller;
use rs_matter_embassy::wireless::{
    EmbassyWifi, EmbassyWifiNetwork, PreexistingGatt, PreexistingWifiRadio,
};

use tinyrlibc as _;

extern crate alloc;

/// The packet buffers of the `embassy-net` stack
#[cfg(not(feature = "esp32"))]
static POOL: ConstStaticCell<StaticPool> = ConstStaticCell::new(StaticPool::new());
/// The packet buffers of the `embassy-net` stack: 10 rather than 16 on the ESP32, which
/// otherwise has too little RAM left for the main stack
#[cfg(feature = "esp32")]
static POOL: ConstStaticCell<StaticPool<1514, 10>> = ConstStaticCell::new(StaticPool::new());

/// The state of the BTP GATT service of Matter
static BTP_CONTEXT: ConstStaticCell<TroubleBtpGattServiceContext> =
    ConstStaticCell::new(TroubleBtpGattServiceContext::new());

macro_rules! mk_static {
    ($t:ty) => {{
        #[cfg(not(feature = "esp32"))]
        {
            static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
            STATIC_CELL.uninit()
        }
        #[cfg(feature = "esp32")]
        alloc::boxed::Box::leak(alloc::boxed::Box::<$t>::new_uninit())
    }};
}

/// The amount of memory for allocating all `rs-matter-stack` futures created during
/// the execution of the `run*` methods.
/// This does NOT include the rest of the Matter stack.
///
/// The futures of `rs-matter-stack` created during the execution of the `run*` methods
/// are allocated in a special way using a small bump allocator which results
/// in a much lower memory usage by those.
///
/// If - for your platform - this size is not enough, increase it until
/// the program runs without panics during the stack initialization.
const BUMP_SIZE: usize = 22000 + BTP_BUMP_SIZE;

/// Heap strictly necessary only for Wifi+BLE and for the only Matter dependency which needs (~4KB) alloc - `x509`
#[cfg(not(feature = "esp32"))]
const HEAP_SIZE: usize = 100 * 1024;
/// On the esp32, we allocate the Matter Stack from heap as well, due to the non-contiguous memory regions on that chip
#[cfg(feature = "esp32")]
const HEAP_SIZE: usize = 140 * 1024;

const RECLAIMED_RAM: usize = esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE;

/// The UDP port to which the user task broadcasts
const REPORT_PORT: u16 = 47000;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_s: Spawner) {
    esp_println::logger::init_logger_from_env();

    info!("Starting...");

    heap_allocator!(size: HEAP_SIZE - RECLAIMED_RAM);
    heap_allocator!(#[ram(reclaimed)] size: RECLAIMED_RAM);

    // Necessary `esp-hal` and `esp-wifi` initialization boilerplate

    let peripherals = esp_hal::init(esp_hal::Config::default());

    // The Seeed XIAO ESP32-C6 routes the radio through an RF switch: GPIO3 low powers it, and
    // GPIO14 low picks the onboard antenna (high: the U.FL connector). The pins keep their level
    // after the drivers are dropped.
    #[cfg(feature = "xiao")]
    {
        use esp_hal::gpio::{Level, Output, OutputConfig};

        Output::new(peripherals.GPIO3, Level::Low, OutputConfig::default());
        Output::new(peripherals.GPIO14, Level::Low, OutputConfig::default());
    }

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    // TEMPORARY: the `ieee802154-sleep` esp-hal branch takes no `FROM_CPU_INTR0`
    esp_rtos::start(timg0.timer0);

    // Allocate the Matter stack.
    // For MCUs, it is best to allocate it statically, so as to avoid program stack blowups (its memory footprint is ~ 35 to 50KB).
    // It is also (currently) a mandatory requirement when the wireless stack variation is used.
    let stack = mk_static!(MatterStack<BUMP_SIZE, EmbassyWifiNetwork>).init_with(
        MatterStack::init(&TEST_DEV_DET, TEST_DEV_COMM, &TEST_DEV_ATT),
    );

    // Create the crypto provider, using the `esp-hal` TRNG/ADC1 as the source of randomness for a reseeding CSPRNG.
    let _trng_source = esp_hal::rng::TrngSource::new(
        peripherals.RNG,
        peripherals.ADC1,
        #[cfg(feature = "esp32")]
        peripherals.I2S0,
    );
    let crypto = default_crypto(
        reseeding_csprng(esp_hal::rng::Trng::try_new().unwrap(), 1000).unwrap(),
        DAC_PRIVKEY,
    );

    let mut weak_rand = crypto.weak_rand().unwrap();

    // Our "light" on-off cluster.
    // It will toggle the light state every 5 seconds
    let on_off = on_off::OnOffHandler::new_standalone(
        Dataver::new_rand(&mut weak_rand),
        LIGHT_ENDPOINT_ID,
        VENDOR_KEYS_START + 0x10,
        TestOnOffDeviceLogic::new(true),
    );

    // Chain our endpoint clusters
    let handler = EmptyHandler
        // The Endpoint 0 system clusters that are ours to provide.
        // The stack adds the operational network clusters (Network Commissioning,
        // General Commissioning, General Diagnostics and Wifi/Thread/Ethernet
        // Diagnostics) on top, because only it knows the network driver state.
        // Chain any extra Endpoint 0 clusters of your own the same way.
        .chain(
            |e, _| e == ROOT_ENDPOINT_ID,
            Async(MatterStack::<0, EmbassyWifiNetwork>::root_handler(
                stack.matter(),
                &(),
                &mut weak_rand,
            )),
        )
        // Our on-off cluster, on Endpoint 1
        .chain(
            |e, c| e == LIGHT_ENDPOINT_ID && c == TestOnOffDeviceLogic::CLUSTER.id,
            Async(on_off::HandlerAdaptor(&on_off)),
        )
        // Each Endpoint needs a Descriptor cluster too
        // Just use the one that `rs-matter` provides out of the box
        .chain(
            |e, c| e == LIGHT_ENDPOINT_ID && c == desc::DescHandler::CLUSTER.id,
            Async(desc::DescHandler::new(Dataver::new_rand(&mut weak_rand)).adapt()),
        );

    // Create a KV BLOB store and load any previously saved state of `rs-matter`
    // `SeqMapKvBlobStore` saves to a user-supplied NOR Flash region
    // However, for this demo and for simplicity, we use a dummy KV BLOB store that does nothing
    let mut store = DummyKvBlobStore;
    stack.startup(&crypto, &mut store).await.unwrap();

    let kv = stack.matter().kv(store);

    // The BLE stack of the application, on the BLE controller of the chip. It runs all the time,
    // so Wi-Fi shares the radio with BLE all the time, not only while Matter commissions.
    let ble_controller = ExternalController::<_, 20>::new(
        BleConnector::new(peripherals.BT, Default::default()).unwrap(),
    );
    // One connection, the one of Matter, as the application only scans. An application that
    // connects to its sensors adds its own connections, and the two L2CAP channels of each.
    let mut ble_resources = HostResources::<DefaultPacketPool, 1, 2>::new();
    let ble_stack = trouble_host::new(ble_controller, &mut ble_resources).build();

    let mut ble_runner = ble_stack.runner();
    let mut central = ble_stack.central();

    // The BTP GATT service of Matter, on the BLE stack of the application
    let btp = TroubleBtpGattService::new(ble_stack.peripheral(), BTP_CONTEXT.take());

    // The Wi-Fi controller, with the settings of the Matter stack, for BLE running at the same time
    let wifi = create_wifi_controller(peripherals.WIFI, ControllerConfig::default(), true).unwrap();

    // What the scan saw, for the user task
    let seen = Seen::new();

    // Run the BLE stack, with the scan reports going to `seen`
    let ble = pin!(async {
        ble_runner.run_with_handler(&seen).await.unwrap();

        Ok(())
    });

    // Scan for advertisements. Passive, and only a tenth of the time, to leave the radio to Wi-Fi
    // and to Matter.
    let scan = pin!(async {
        let mut scanner = Scanner::new(&mut central);

        let config = ScanConfig {
            active: false,
            interval: Duration::from_millis(1000),
            window: Duration::from_millis(100),
            ..Default::default()
        };

        // Scans until dropped
        let _session = scanner.scan(&config).await.unwrap();

        pending().await
    });

    // Run the Matter stack with our handler
    // Using `pin!` is completely optional, but reduces the size of the final future
    //
    // This step can be repeated in that the stack can be stopped and started multiple times, as needed.
    let matter = pin!(stack.run_wifi(
        // The `embassy-net` driver and the network controller over the Wi-Fi controller, and
        // the BTP GATT service, all made by the application
        EmbassyWifi::new(
            PreexistingWifiRadio::new(
                EnetLegacyDriver::new(Interface::station()),
                EspWifiController::new(wifi),
                PreexistingGatt(btp),
            ),
            POOL.take(),
            weak_rand,
            // Unused, as the BLE stack is the one of the application
            false,
            stack,
        ),
        // The crypto provider
        &crypto,
        // Our `AsyncHandler` + `AsyncMetadata` impl
        (NODE, handler),
        // The Matter stack needs a blob store to store its state
        kv,
        // The user task, which reports what the scan saw
        Report { seen: &seen },
    ));

    // Run Matter, BLE and the scan
    select3(matter, ble, scan).coalesce().await.unwrap();
}

/// How many advertisements the scan saw
struct Seen(Mutex<Cell<u32>>);

impl Seen {
    const fn new() -> Self {
        Self(Mutex::new(Cell::new(0)))
    }

    fn get(&self) -> u32 {
        self.0.lock(Cell::get)
    }
}

impl EventHandler for Seen {
    fn on_adv_reports(&self, reports: LeAdvReportsIter) {
        let count = reports.len() as u32;

        self.0.lock(|seen| seen.set(seen.get().wrapping_add(count)));
    }
}

/// The user task of the Matter stack: reports what the scan saw, over the native stack of the
/// operational network
struct Report<'a> {
    seen: &'a Seen,
}

impl UserTask for Report<'_> {
    async fn run<S, N>(&mut self, net_stack: S, _netif: N) -> Result<(), Error>
    where
        S: NetStack,
        N: NetifDiag + NetChangeNotif,
    {
        // `None` if the stack of the network is not the one of `embassy-net`
        if net_stack
            .run_native(EnetReport { seen: self.seen })
            .await
            .is_none()
        {
            warn!("Not an `embassy-net` network, no reports");
        }

        // The stack stops when the user task returns
        pending().await
    }
}

/// Broadcasts how many advertisements the scan saw, over the `embassy-net` interface of the
/// operational network, every 10 seconds
struct EnetReport<'a> {
    seen: &'a Seen,
}

impl<'e> NativeTask<'e> for EnetReport<'_> {
    type StackId = EnetStackId;
    type Output = ();

    async fn run(self, iface: Iface<'e>) {
        let mut socket = UdpSocket::new(iface.stack()).unwrap();
        socket
            .bind(REPORT_PORT, ListenSocketAddr::UNSPECIFIED)
            .unwrap();

        let to = SocketAddr::new(Ipv4Addr::BROADCAST.into(), REPORT_PORT);

        loop {
            Timer::after(Duration::from_secs(10)).await;

            let report = alloc::format!("{} BLE advertisements seen\n", self.seen.get());

            if let Err(e) = socket.send_slice(report.as_bytes(), to).await {
                warn!("Report not sent: {e:?}");
            } else {
                info!("Report sent: {}", report.trim_end());
            }
        }
    }
}

/// Endpoint 0 (the root endpoint) always runs
/// the hidden Matter system clusters, so we pick ID=1
const LIGHT_ENDPOINT_ID: u16 = 1;

/// The Matter Light device Node
const NODE: Node = Node {
    endpoints: &[
        MatterStack::<0, EmbassyWifiNetwork>::wifi_root_endpoint(),
        Endpoint::new(
            LIGHT_ENDPOINT_ID,
            devices!(DEV_TYPE_ON_OFF_LIGHT),
            clusters!(desc::DescHandler::CLUSTER, TestOnOffDeviceLogic::CLUSTER),
        ),
    ],
};
