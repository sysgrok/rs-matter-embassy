use core::marker::PhantomData;
use core::pin::pin;

use crate::ble::BtpGattContext;
use embassy_net::driver::Driver;
use embassy_net::Pool;

use crate::enet::{create_enet_stack, EnetNetif, EnetPool, EnetStack};
use crate::enet::{EnetMatterTcpBuffers, EnetMatterTcpBuffersAccess};
use crate::eth::{remove_iface, EmbassyNetContext, EnetContextRef};
use crate::matter::crypto::Rng;
use crate::matter::dm::clusters::gen_diag::InterfaceTypeEnum;
use crate::matter::dm::clusters::net_comm::NetCtl;
use crate::matter::dm::clusters::wifi_diag::{WifiDiag, WirelessDiag};
use crate::matter::dm::networks::wireless::WifiNetworks;
use crate::matter::dm::networks::NetChangeNotif;
use crate::matter::error::Error;
#[cfg(feature = "_matter-tcp")]
use crate::matter::transport::network::tcp::TcpConfig;
use crate::matter::utils::futures::{select, Coalesce};
use crate::stack::ble::GattPeripheral;
use crate::stack::network::{Embedding, StackNetwork, WifiStackNetwork};
use crate::stack::wireless::{
    GattDriver, GattTask, WifiCoexDriver, WifiCoexTask, WifiDriver, WifiTask,
};
use crate::stack::MatterStack;

use super::{EmbassyGatt, PreexistingBle};

#[cfg(feature = "esp")]
pub mod esp_wifi;
#[cfg(feature = "rp")]
pub mod rp_wifi;

/// The network of a `MatterStack` that runs Wifi with [`EmbassyWifi`]: the networks store
/// `S`, and the contexts of `embassy-net` and of the BLE controller, which the stack holds
/// so that they can be statically allocated. The Matter-over-TCP buffers of the `embassy-net`
/// context are `B`: an `EnetMatterTcpBuffers` of the sizes the node needs.
pub struct EmbassyWifiNetwork<S = WifiNetworks, B = EnetMatterTcpBuffers>(
    PhantomData<fn() -> (S, B)>,
);

impl<S, B> StackNetwork for EmbassyWifiNetwork<S, B>
where
    S: WifiStackNetwork<Context = ()>,
    B: EnetMatterTcpBuffersAccess,
{
    type Store = S::Store;
    type Context = EmbassyGatt<EmbassyNetContext<B>>;
}

impl<S, B> WifiStackNetwork for EmbassyWifiNetwork<S, B>
where
    S: WifiStackNetwork<Context = ()>,
    B: EnetMatterTcpBuffersAccess,
{
}

/// The radio of a pre-existing, already created Wifi driver, network controller and BLE controller
/// or GATT peripheral (see [`PreexistingBle`]), rather than one which creates them when the Matter
/// stack needs them.
pub struct PreexistingWifiRadio<D, C, B>(D, C, B);

impl<D, C, B> PreexistingWifiRadio<D, C, B> {
    /// Create a new instance of the `PreexistingWifiRadio` type.
    ///
    /// # Arguments
    /// - `enet_wifi_driver` - The `embassy-net` driver of the Wifi interface.
    /// - `net_ctl` - The network controller of the Wifi interface.
    /// - `ble` - The BLE controller, or a GATT peripheral of the user in a `PreexistingGatt`.
    pub const fn new(enet_wifi_driver: D, net_ctl: C, ble: B) -> Self {
        Self(enet_wifi_driver, net_ctl, ble)
    }
}

impl<D, C, B, R, P> WifiDriver for EmbassyWifi<'_, PreexistingWifiRadio<D, C, B>, R, P>
where
    D: Driver,
    C: NetCtl + NetChangeNotif + WirelessDiag + WifiDiag,
    R: Rng + Copy,
    P: Pool,
{
    // The operational task receives `&self.radio.1` (a `&C`), so the chain net-ctl type
    // is `&'a C`. `&C` satisfies the diag/net-ctl bounds via the blanket impls.
    type NetCtl<'a>
        = &'a C
    where
        Self: 'a;

    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: WifiTask,
    {
        self.runner
            .run(&mut self.radio.0, &self.radio.1, task)
            .await
    }
}

impl<D, C, B, R, P> WifiCoexDriver for EmbassyWifi<'_, PreexistingWifiRadio<D, C, B>, R, P>
where
    D: Driver,
    C: NetCtl + NetChangeNotif + WirelessDiag + WifiDiag,
    B: PreexistingBle,
    R: Rng + Copy,
    P: Pool,
{
    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: WifiCoexTask,
    {
        let gatt = self
            .radio
            .2
            .gatt(self.runner.ble_rand(), self.runner.ble_context());

        self.runner
            .run_coex(&mut self.radio.0, &self.radio.1, gatt, task)
            .await
    }
}

impl<D, C, B, R, P> GattDriver for EmbassyWifi<'_, PreexistingWifiRadio<D, C, B>, R, P>
where
    B: PreexistingBle,
    R: Rng + Copy,
    P: Pool,
{
    async fn run<A>(&mut self, mut task: A) -> Result<(), Error>
    where
        A: GattTask,
    {
        task.run(
            self.radio
                .2
                .gatt(self.runner.ble_rand(), self.runner.ble_context()),
        )
        .await
    }
}

/// The Wifi drivers of the stack over `embassy-net`, one for each of the radios `T`, with the
/// packet buffers of the `embassy-net` stack coming from the pool `P`.
pub struct EmbassyWifi<'a, T, R, P: 'static> {
    radio: T,
    runner: EnetWifiRunner<'a, R, P>,
}

impl<'a, T, R, P> EmbassyWifi<'a, T, R, P>
where
    P: Pool,
{
    /// Create a new instance of the `EmbassyWifi` type.
    ///
    /// # Arguments
    /// - `radio` - The Wifi radio
    /// - `pool` - The packet pool of the `embassy-net` stack; see [`EnetPool`]
    /// - `rand` - The random number generator
    /// - `use_ble_random_addr` - Whether to use a random BLE address
    /// - `stack` - The Matter stack
    pub fn new<const B: usize, S, E, M>(
        radio: T,
        pool: &'static mut P,
        rand: R,
        use_ble_random_addr: bool,
        stack: &'a MatterStack<'a, B, S, E>,
    ) -> Self
    where
        S: StackNetwork<Context = EmbassyGatt<EmbassyNetContext<M>>>,
        E: Embedding,
        M: EnetMatterTcpBuffersAccess,
    {
        Self::wrap(
            radio,
            pool,
            rand,
            use_ble_random_addr,
            stack.context().net_context(),
            stack.context().ble_context(),
        )
    }

    /// Wrap the `EmbassyWifi` type around a Wifi radio and a network context.
    pub const fn wrap<M>(
        radio: T,
        pool: &'static mut P,
        rand: R,
        use_ble_random_addr: bool,
        context: &'a EmbassyNetContext<M>,
        ble_context: &'a BtpGattContext,
    ) -> Self
    where
        M: EnetMatterTcpBuffersAccess,
    {
        Self {
            radio,
            runner: EnetWifiRunner::new(pool, rand, use_ble_random_addr, context, ble_context),
        }
    }

    /// Configure the Matter-over-TCP timeouts and keep-alive settings for this interface.
    #[cfg(feature = "_matter-tcp")]
    pub const fn with_tcp_config(mut self, tcp_config: &'a TcpConfig) -> Self {
        self.runner.tcp_config = tcp_config;
        self
    }
}

/// What the Wifi drivers have in common, whatever their radio: running a task of
/// the stack over an `embassy-net` driver.
///
/// For implementing the Wifi drivers of the stack for a radio this crate does not know.
pub struct EnetWifiRunner<'a, R, P: 'static> {
    pool: EnetPool<P>,
    rand: R,
    use_ble_random_addr: bool,
    #[cfg(feature = "_matter-tcp")]
    tcp_config: &'a TcpConfig,
    context: EnetContextRef<'a>,
    ble_context: &'a BtpGattContext,
}

impl<'a, R, P> EnetWifiRunner<'a, R, P>
where
    P: Pool,
{
    #[cfg(feature = "_matter-tcp")]
    const DEFAULT_TCP_CONFIG: TcpConfig = TcpConfig::new();

    /// Create a new instance of the `EnetWifiRunner` type.
    pub const fn new<M>(
        pool: &'static mut P,
        rand: R,
        use_ble_random_addr: bool,
        context: &'a EmbassyNetContext<M>,
        ble_context: &'a BtpGattContext,
    ) -> Self
    where
        M: EnetMatterTcpBuffersAccess,
    {
        Self {
            pool: EnetPool::new(pool),
            rand,
            use_ble_random_addr,
            #[cfg(feature = "_matter-tcp")]
            tcp_config: &Self::DEFAULT_TCP_CONFIG,
            context: context.parts(),
            ble_context,
        }
    }

    /// Configure the Matter-over-TCP timeouts and keep-alive settings for this interface.
    #[cfg(feature = "_matter-tcp")]
    pub const fn with_tcp_config(mut self, tcp_config: &'a TcpConfig) -> Self {
        self.tcp_config = tcp_config;
        self
    }
}

impl<'a, R, P> EnetWifiRunner<'a, R, P>
where
    R: Rng + Copy,
    P: Pool,
{
    /// Return the random number generator for the BLE address, if a random one should be used.
    pub fn ble_rand(&self) -> Option<R> {
        self.use_ble_random_addr.then_some(self.rand)
    }

    /// Return the GATT peripheral context.
    pub const fn ble_context(&self) -> &'a BtpGattContext {
        self.ble_context
    }

    /// Run a Wifi task over the given driver and network controller.
    pub async fn run<D, C, A>(
        &mut self,
        mut driver: D,
        net_ctl: C,
        mut task: A,
    ) -> Result<(), Error>
    where
        D: Driver,
        C: NetCtl + NetChangeNotif + WirelessDiag + WifiDiag,
        A: WifiTask,
    {
        let mut storage = self.context.storage.lock().await;
        let mut mdns = self.context.mdns.lock().await;

        let mdns = &mut *mdns;

        let mut rand = self.rand;
        let mut seed = [0; core::mem::size_of::<u64>()];
        rand.fill_bytes(&mut seed);

        let (iface, mut runner) = create_enet_stack(
            &mut driver,
            &mut self.pool,
            &mut storage,
            u64::from_le_bytes(seed),
        )?;
        let _iface_guard = scopeguard::guard(iface, remove_iface);

        #[cfg(feature = "_matter-tcp")]
        let net_stack = EnetStack::new_with_tcp_slots(
            iface,
            self.context.tcp_buffers,
            self.context.matter_tcp_buffers,
            self.tcp_config,
        );
        #[cfg(not(feature = "_matter-tcp"))]
        let net_stack = EnetStack::new(iface);
        let netif = EnetNetif::new(iface, InterfaceTypeEnum::WiFi);

        let mut main = pin!(task.run(&net_stack, &netif, &net_ctl, mdns));
        let mut run = pin!(async {
            runner.run().await;
            #[allow(unreachable_code)]
            Ok(())
        });

        select(&mut main, &mut run).coalesce().await
    }

    /// Run a Wifi task with concurrent commissioning over the given driver, network
    /// controller and GATT peripheral.
    pub async fn run_coex<D, C, G, A>(
        &mut self,
        mut driver: D,
        net_ctl: C,
        mut gatt: G,
        mut task: A,
    ) -> Result<(), Error>
    where
        D: Driver,
        C: NetCtl + NetChangeNotif + WirelessDiag + WifiDiag,
        G: GattPeripheral,
        A: WifiCoexTask,
    {
        let mut storage = self.context.storage.lock().await;
        let mut mdns = self.context.mdns.lock().await;

        let mdns = &mut *mdns;
        let mut rand = self.rand;
        let mut seed = [0; core::mem::size_of::<u64>()];
        rand.fill_bytes(&mut seed);

        let (iface, mut runner) = create_enet_stack(
            &mut driver,
            &mut self.pool,
            &mut storage,
            u64::from_le_bytes(seed),
        )?;
        let _iface_guard = scopeguard::guard(iface, remove_iface);

        #[cfg(feature = "_matter-tcp")]
        let net_stack = EnetStack::new_with_tcp_slots(
            iface,
            self.context.tcp_buffers,
            self.context.matter_tcp_buffers,
            self.tcp_config,
        );
        #[cfg(not(feature = "_matter-tcp"))]
        let net_stack = EnetStack::new(iface);
        let netif = EnetNetif::new(iface, InterfaceTypeEnum::WiFi);

        let mut main = pin!(task.run(&net_stack, &netif, &net_ctl, mdns, &mut gatt));
        let mut run = pin!(async {
            runner.run().await;
            #[allow(unreachable_code)]
            Ok(())
        });

        select(&mut main, &mut run).coalesce().await
    }
}
