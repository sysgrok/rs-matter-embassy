//! BLE: `TroubleBtpGattPeripheral` - an implementation of the `GattPeripheral` trait from
//! `rs-matter`, on top of the pure-Rust `trouble-host` BLE stack.
//!
//! `TroubleBtpGattService` is the same, but over a `trouble-host` stack which the user builds,
//! e.g. to use the central role of the same BLE controller too.

#![allow(clippy::useless_conversion)] // https://github.com/embassy-rs/trouble/issues/248
#![allow(clippy::needless_borrows_for_generic_args)] // In latest trouble-host: ^^^^^^^^ help: change this to: `External`

use core::cell::Cell;
use core::fmt::Debug;
use core::ops::Deref;
use core::pin::pin;

use rs_matter::crypto::Rng;
use rs_matter::error::{Error, ErrorCode};
use rs_matter::stack::ble::GattPeripheral;
use rs_matter::transport::network::btp::{
    AdvData, Btp, C1_CHARACTERISTIC_UUID, C2_CHARACTERISTIC_UUID, MATTER_BLE_SERVICE_UUID16,
};
use rs_matter::transport::network::BtAddr;
use rs_matter::utils::futures::{select, Coalesce};
use rs_matter::utils::init::{init, init_from_closure, Init};
use rs_matter::utils::storage::Vec;
use rs_matter::utils::sync::blocking::Mutex;
use rs_matter::utils::sync::{IfMutex, Notification};

use trouble_host::att::{AttClient, AttReq, AttRsp};
use trouble_host::prelude::*;
use trouble_host::{self, BleHostError, HostResources};

use super::ControllerRef;
use crate::fmt::Bytes;

/// The `bt-hci` controller contract of the selected BLE backend.
pub use trouble_host::Controller;

/// The BTP GATT context of the selected BLE backend.
pub type BtpGattContext = TroubleBtpGattContext;

/// The BTP GATT peripheral of the selected BLE backend.
pub type BtpGattPeripheral<'a, R, C> = TroubleBtpGattPeripheral<'a, R, C>;

const MAX_CONNECTIONS: usize = 1;
const MAX_MTU_SIZE: usize = DefaultPacketPool::MTU;
const MAX_CHANNELS: usize = 2;
const ADV_SETS: usize = 1;

pub type GPHostResources =
    HostResources<DefaultPacketPool, MAX_CONNECTIONS, MAX_CHANNELS, ADV_SETS>;

type External = [u8; 0];

// GATT Server definition
#[gatt_server]
struct Server {
    matter_service: MatterService,
}

/// Matter service
#[gatt_service(uuid = MATTER_BLE_SERVICE_UUID16)]
struct MatterService {
    #[characteristic(uuid = C1_CHARACTERISTIC_UUID, write)]
    c1: External,
    #[characteristic(uuid = C2_CHARACTERISTIC_UUID, write, indicate)]
    c2: External,
}

/// The state of the `TroubleBtpGattPeripheral` struct.
/// Isolated as a separate struct to allow for `const fn` construction
/// and static allocation.
pub struct TroubleBtpGattContext {
    resources: IfMutex<GPHostResources>,
    service: TroubleBtpGattServiceContext,
}

impl TroubleBtpGattContext {
    /// Create a new instance.
    #[allow(clippy::large_stack_frames)]
    #[inline(always)]
    pub const fn new() -> Self {
        Self {
            resources: IfMutex::new(GPHostResources::new()),
            service: TroubleBtpGattServiceContext::new(),
        }
    }

    /// Return an in-place initializer for the type.
    pub fn init() -> impl Init<Self> {
        init!(Self {
            // SAFETY: `HostResources` is a bunch of `MaybeUninit`s, so it needs no initialization
            resources <- IfMutex::init(unsafe { init_from_closure(|_| Ok(())) }),
            service <- TroubleBtpGattServiceContext::init(),
        })
    }

    /// The handle of the connection to the peer, while there is one.
    #[allow(dead_code)]
    pub(crate) fn conn_handle(&self) -> Option<u16> {
        self.service.conn_handle()
    }

    // pub(crate) fn reset(&self) -> Result<(), ()> {
    //     unwrap!(self.ind
    //         .try_lock()
    //         .map(|mut ind| {
    //             ind.data.clear();
    //         })); // TODO

    //     Ok(())
    // }
}

impl Default for TroubleBtpGattContext {
    // TODO
    #[allow(clippy::large_stack_frames)]
    #[inline(always)]
    fn default() -> Self {
        Self::new()
    }
}

/// The state of the `TroubleBtpGattService` struct.
/// Isolated as a separate struct to allow for `const fn` construction
/// and static allocation.
pub struct TroubleBtpGattServiceContext {
    ind_buf: IfMutex<Vec<u8, MAX_MTU_SIZE>>,
    /// The handle of the connection to the peer, while there is one
    conn_handle: Mutex<Cell<Option<u16>>>,
}

impl TroubleBtpGattServiceContext {
    /// Create a new instance.
    pub const fn new() -> Self {
        Self {
            ind_buf: IfMutex::new(Vec::new()),
            conn_handle: Mutex::new(Cell::new(None)),
        }
    }

    /// Return an in-place initializer for the type.
    pub fn init() -> impl Init<Self> {
        init!(Self {
            ind_buf <- IfMutex::init(Vec::init()),
            conn_handle: Mutex::new(Cell::new(None)),
        })
    }

    fn conn_handle(&self) -> Option<u16> {
        self.conn_handle.lock(Cell::get)
    }

    fn set_conn_handle(&self, conn_handle: Option<u16>) {
        self.conn_handle.lock(|cell| cell.set(conn_handle));
    }
}

impl Default for TroubleBtpGattServiceContext {
    fn default() -> Self {
        Self::new()
    }
}

/// A GATT peripheral implementation for the BTP protocol in `rs-matter` via `trouble-host`.
/// Implements the `GattPeripheral` trait.
pub struct TroubleBtpGattPeripheral<'a, R, C>
where
    R: Rng + Copy,
    C: Controller,
{
    // TODO: Ideally this should be the controller itself, but this is not possible
    // until `bt-hci` is updated with `impl<C: Controller>` Controller for &C {}`
    ble_ctl: C,
    rand: Option<R>,
    context: &'a TroubleBtpGattContext,
}

impl<'a, R, C> TroubleBtpGattPeripheral<'a, R, C>
where
    R: Rng + Copy,
    C: Controller,
{
    /// Create a new instance.
    ///
    /// Creation might fail if the GATT context cannot be reset, so user should ensure
    /// that there are no other GATT peripherals running before calling this function.
    pub const fn new(ble_ctl: C, rand: Option<R>, context: &'a TroubleBtpGattContext) -> Self {
        Self {
            ble_ctl,
            rand,
            context,
        }
    }

    /// Run the GATT peripheral.
    pub async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        service_adv_data: &AdvData,
    ) -> Result<(), Error> {
        let context = self.context;

        let mut resources = context.resources.lock().await;

        let controller = ControllerRef::new(&self.ble_ctl);

        let stack = trouble_host::new(controller, &mut resources);

        let stack = if let Some(mut rand) = self.rand {
            // Generate a valid BLE Static Random Address
            // - Two most significant bits must be 11 (static random address)
            // - Lower 46 bits must contain at least one 0 and one 1
            let address: [u8; 6] = loop {
                let addr = rand.next_u64() & 0x3f_ff_ff_ff_ff_ff;
                if addr != 0 && addr != 0x3f_ff_ff_ff_ff_ff {
                    // A BLE BD_ADDR is little-endian, so its most-significant byte -- the
                    // one that must carry the 0b11 static-random type bits -- is the last of
                    // the six. Emit little-endian so the 0xc0 lands on address[5].
                    break (addr | 0xc0_00_00_00_00_00).to_le_bytes()[..6]
                        .try_into()
                        .unwrap();
                }
            };

            info!("Random GATT address = {:?}", address);

            stack.set_random_address(Address::random(address))
        } else {
            stack
        };

        let stack = stack.build();

        let runner = stack.runner();
        let mut service = TroubleBtpGattService::new(stack.peripheral(), &context.service);

        // TODO: The `rs-matter` stack stops BLE by dropping this future when a commissioning window
        // closes. The advertiser and the connection then only queue their stop and disconnect
        // requests for the runner, which is dropped along with them, so nothing reaches the
        // controller. A controller that outlives `run` (see `ControllerGattPeripheral`) keeps
        // advertising until the next `run` resets it. A fix needs `GattPeripheral::run` to be told
        // to stop and then awaited, instead of dropped.
        let mut ble_task = pin!(Self::run_ble(runner));
        let mut service_task = pin!(service.run(btp, service_name, service_adv_data));

        select(&mut ble_task, &mut service_task).coalesce().await?;

        Ok(())
    }

    async fn run_ble(
        mut runner: Runner<'_, impl Controller, impl PacketPool>,
    ) -> Result<(), Error> {
        loop {
            runner.run().await.map_err(to_matter_err)?;
        }
    }
}

impl<R, C> GattPeripheral for TroubleBtpGattPeripheral<'_, R, C>
where
    R: Rng + Copy,
    C: Controller,
{
    async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        adv_data: &AdvData,
    ) -> Result<(), Error> {
        TroubleBtpGattPeripheral::run(self, btp, service_name, adv_data)
            .await
            .map_err(|_| {
                error!("Running TroubleBtpGattPeripheral failed");
                ErrorCode::BtpError
            })?;

        Ok(())
    }
}

/// A GATT peripheral implementation for the BTP protocol in `rs-matter`, over a `trouble-host`
/// stack which the user builds and runs, e.g. to use the central role of the same BLE controller
/// too. The stack has to use the default packet pool, and needs room for one connection more
/// than the user's own ones. Implements the `GattPeripheral` trait.
///
/// The Matter stack gets it in a `PreexistingGatt`, as in the `light_wifi_ble_central` ESP example.
pub struct TroubleBtpGattService<'a, C>
where
    C: Controller,
{
    peripheral: Peripheral<'a, C, DefaultPacketPool>,
    context: &'a TroubleBtpGattServiceContext,
}

impl<'a, C> TroubleBtpGattService<'a, C>
where
    C: Controller,
{
    /// Create a new instance.
    ///
    /// # Arguments
    /// - `peripheral` - the peripheral role of the stack (`Stack::peripheral`)
    /// - `context` - the GATT service context
    ///
    /// The `Runner` of the stack has to run while the service runs.
    pub const fn new(
        peripheral: Peripheral<'a, C, DefaultPacketPool>,
        context: &'a TroubleBtpGattServiceContext,
    ) -> Self {
        Self {
            peripheral,
            context,
        }
    }

    /// Run the GATT service: advertise, serve the peer which connects, and advertise again once
    /// it is gone.
    pub async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        service_adv_data: &AdvData,
    ) -> Result<(), Error> {
        info!("Starting advertising and GATT service");

        let context = self.context;

        // No handle from an earlier run is valid any more
        context.set_conn_handle(None);

        let mut ind_buf = context.ind_buf.lock().await;

        unwrap!(ind_buf.resize_default(MAX_MTU_SIZE));

        let server = unwrap!(Server::new_with_config(GapConfig::Peripheral(
            PeripheralConfig {
                name: "TrouBLE",                                             // TODO
                appearance: &appearance::power_device::GENERIC_POWER_DEVICE, // TODO
            }
        )));

        loop {
            let conn = Self::advertise(service_name, service_adv_data, &mut self.peripheral)
                .await
                .map_err(to_matter_err)?;

            let conn = conn
                .with_attribute_server(server.deref())
                .map_err(to_matter_err)?;

            context.set_conn_handle(Some(conn.raw().handle().raw()));

            btp.reset();

            let ind_ack = Notification::new();

            let events = Self::handle_events(&server, &conn, &ind_ack, btp);
            let indications = Self::handle_indications(&server, &conn, &mut ind_buf, &ind_ack, btp);

            select(events, indications).coalesce().await?;

            // A controller with room for one connection only (as the nRF one is set up) refuses
            // to advertise until this one is gone
            Self::disconnect(&conn).await;

            context.set_conn_handle(None);
        }
    }

    /// Disconnect, unless the peer has already, and wait until the controller has dropped the
    /// link.
    async fn disconnect(conn: &GattConnection<'_, '_, DefaultPacketPool>) {
        if conn.raw().is_connected() {
            conn.raw().disconnect();

            while !matches!(conn.next().await, GattConnectionEvent::Disconnected { .. }) {}
        }
    }

    /// Create an advertiser to use to connect to a BLE Central, and wait for it to connect.
    async fn advertise<'p, CC: Controller>(
        service_name: &str,
        service_adv_data: &AdvData,
        peripheral: &mut Peripheral<'p, CC, DefaultPacketPool>,
    ) -> Result<Connection<'p, DefaultPacketPool>, BleHostError<CC::Error>> {
        let service_adv_enc_data = service_adv_data
            .service_payload_iter()
            .collect::<Vec<_, 8>>();

        let adv_data = [
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::ServiceData16 {
                uuid: MATTER_BLE_SERVICE_UUID16.to_le_bytes(),
                data: &service_adv_enc_data,
            },
            AdStructure::CompleteLocalName(service_name.as_bytes()),
        ];

        let mut adv_enc_data = [0; 31];
        let len = AdStructure::encode_slice(&adv_data, &mut adv_enc_data)?;

        let advertiser = peripheral
            .advertise(
                &Default::default(),
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_enc_data[..len],
                    scan_data: &[],
                },
            )
            .await?;

        info!("GATT: Advertising");

        let conn = advertiser.accept().await?;

        info!("GATT: Connection established");

        Ok(conn)
    }

    /// Stream events until the connection closes or the other peer unsibscribes from char C2.
    async fn handle_events(
        server: &Server<'_>,
        conn: &GattConnection<'_, '_, DefaultPacketPool>,
        ind_ack: &Notification,
        btp: &Btp,
    ) -> Result<(), Error> {
        fn to_bt_addr(addr: &BdAddr) -> BtAddr {
            let raw = addr.raw();
            BtAddr([raw[0], raw[1], raw[2], raw[3], raw[4], raw[5]])
        }

        let mut subscribed = false;

        loop {
            match conn.next().await {
                GattConnectionEvent::Disconnected { reason } => {
                    info!("GATT: Disconnect: {:?}", reason);
                    break;
                }
                GattConnectionEvent::Gatt { event } => match event.payload().incoming() {
                    AttClient::Request(AttReq::Write {
                        handle,
                        data: bytes,
                    }) => {
                        if handle == server.matter_service.c1.handle {
                            trace!(
                                "GATT: C1 Write {} len {} / MTU {}",
                                Bytes(bytes),
                                bytes.len(),
                                conn.raw().att_mtu()
                            );

                            btp.process_incoming(
                                Some(conn.raw().att_mtu()),
                                to_bt_addr(&conn.raw().peer_address().addr),
                                bytes,
                            )
                            .map_err(to_matter_err)?;

                            Self::write_reply(event).await?;
                        } else if Some(handle) == server.matter_service.c2.cccd_handle {
                            let subscription_req = bytes[0] != 0;

                            trace!("GATT: Write to C2 CCC descriptor: {:?}", bytes);

                            // NOTE: We MUST let the attribute server process the CCCD write
                            // (via `accept`) rather than replying to it ourselves, so that
                            // `trouble-host` records the subscription in its own CCCD table.
                            // `Characteristic::indicate` in `handle_indications` consults that
                            // table (`should_indicate`) and silently drops the indication if the
                            // peer is not registered as subscribed there.
                            Self::accept(event).await?;

                            if subscription_req {
                                if !subscribed {
                                    info!("GATT: Peer subscribed");
                                    subscribed = true;
                                    ind_ack.notify();
                                }
                            } else if subscribed {
                                info!("GATT: Peer unsubscribed");
                                break;
                            }
                        } else {
                            Self::accept(event).await?;
                        }
                    }
                    _ => Self::accept(event).await?,
                },
                _ => (),
            }
        }

        info!("GATT: Events task finished");

        Ok(())
    }

    /// Handle outgoing data from Btp as indications
    async fn handle_indications(
        server: &Server<'_>,
        conn: &GattConnection<'_, '_, DefaultPacketPool>,
        ind_buf: &mut [u8],
        ind_ack: &Notification,
        btp: &Btp,
    ) -> Result<(), Error> {
        // Wait until `handle_events` indicates to us
        // that the peer did subscribe to char C2
        ind_ack.wait().await;

        loop {
            let len = btp.process_outgoing(Some(conn.raw().att_mtu()), ind_buf)?;
            if len > 0 {
                let data = &ind_buf[..len];

                // Sends the indication and then blocks until the peer's
                // `HandleValueConfirmation` is received (or the 30s ATT transaction
                // timeout elapses, in which case the connection is torn down).
                //
                // NOTE: As of `trouble-host` commit 50d0f9f, the indication confirmation
                // is consumed internally by `trouble-host` and is NO LONGER surfaced as a
                // `GattConnectionEvent` in `handle_events` - hence waiting for it here,
                // rather than via a separate notification signalled from the events task.
                server
                    .matter_service
                    .c2
                    .indicate_raw(conn, data, false)
                    .await
                    .map_err(to_matter_err)?;

                trace!("GATT: Indicate {} len {}", Bytes(data), len);
            } else {
                btp.wait_outgoing().await;
            }
        }
    }

    async fn write_reply(event: GattEvent<'_, '_, DefaultPacketPool>) -> Result<(), Error> {
        event
            .into_payload()
            .reply(AttRsp::Write)
            .await
            .map_err(to_matter_err)
    }

    async fn accept(event: GattEvent<'_, '_, DefaultPacketPool>) -> Result<(), Error> {
        match event.accept() {
            Ok(reply) => {
                reply.send().await;
            }
            Err(e) => {
                warn!("GATT: Error accepting event: {:?}", e);
            }
        }

        Ok(())
    }
}

impl<C> GattPeripheral for TroubleBtpGattService<'_, C>
where
    C: Controller,
{
    async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        adv_data: &AdvData,
    ) -> Result<(), Error> {
        TroubleBtpGattService::run(self, btp, service_name, adv_data)
            .await
            .map_err(|_| {
                error!("Running TroubleBtpGattService failed");
                ErrorCode::BtpError
            })?;

        Ok(())
    }
}

fn to_matter_err<E: Debug>(err: E) -> Error {
    error!("BLE error: {:?}", debug2format!(err)); // TODO: defmt
    ErrorCode::BtpError.into()
}
