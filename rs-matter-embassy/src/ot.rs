//! Network interface: `OtNetif` - a `Netif` trait implementation for `openthread`
//! mDNS impl: `OtMdns` - an mDNS trait implementation for `openthread` using Thread SRP

use core::fmt::Write;
use core::future::{poll_fn, ready, Future};
use core::net::{IpAddr, Ipv4Addr, SocketAddr};

use openthread::{
    Channels, DnsResponse, OpenThread, OtError, OtOptions, OtResources, OtSrpResources,
    OtUdpResources, RamSettings, RamSettingsChange, SettingsKey, SharedRamSettings, SrpConf,
    SrpService, UdpSocket,
};
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
use openthread::{TcpListener, TcpSocket};

use rs_matter::crypto::Crypto;
use rs_matter::fabric::MAX_FABRICS;
use rs_matter::persist::KvBlobStoreAccess;
use rs_matter::stack::mdns::Mdns;
use rs_matter::stack::net::{NativeStackId, NativeTask, NetSocket, NetStack};
use rs_matter::stack::network::Embedding;
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
use rs_matter::stack::tcp::{
    NetTcpStack, TcpConfig, TcpNetwork, TcpNetworkBuffers, TcpNetworkRead, TcpNetworkSocket,
    TcpNetworkSockets, TcpNetworkWrite,
};
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
use rs_matter::transport::network::tcp::FRAME_HDR_LEN;
use rs_matter::transport::network::{
    Address, MatterLocalService, NetworkMulticast, NetworkReceive, NetworkSend,
};
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
use rs_matter::transport::MAX_RX_BUF_SIZE;
use rs_matter::Matter;

use crate::error::to_net_error;
use crate::fmt::Bytes;

use crate::matter::dm::clusters::gen_diag::{InterfaceTypeEnum, NetifDiag, NetifInfo};
use crate::matter::dm::clusters::net_comm::{
    NetCtl, NetCtlError, NetworkScanInfo, NetworkType, WirelessCreds,
};
use crate::matter::dm::clusters::thread_diag::{
    MacCounters, MleCounters, NeighborTable, NetworkFaultEnum, OperationalDatasetComponents,
    RouteTable, RoutingRoleEnum, SecurityPolicy, ThreadDiag,
};
use crate::matter::dm::clusters::wifi_diag::WirelessDiag;
use crate::matter::dm::networks::NetChangeNotif;
use crate::matter::error::Error;
use crate::matter::error::ErrorCode;
use crate::matter::persist::VENDOR_KEYS_START;
use crate::matter::transport::network::mdns::{DottedName, MdnsRemoteService, MdnsTxt};
use crate::matter::transport::network::MatterRemoteService;
use crate::matter::transport::MdnsResponder;
use crate::matter::utils::futures::{select, select3, Coalesce};
use crate::matter::utils::init::zeroed;
use crate::matter::utils::init::{init, Init};
use crate::matter::utils::storage::{String, Vec};
use crate::matter::utils::sync::blocking::raw::MatterRawMutex;
use crate::matter::utils::sync::blocking::Mutex;
use crate::matter::utils::sync::MaybeSend;
use crate::matter::utils::timers::{Duration, Instant, Timer};

/// Re-export the `openthread` crate
pub mod openthread {
    pub use openthread::*;
}

/// The default number of UDP sockets in [`OtMatterResources`]: one, the Matter protocol's.
pub const OT_MAX_UDP_SOCKETS_DEFAULT: usize = 1;

/// The default size of the UDP receive buffer in [`OtMatterResources`]. The received packets of
/// all sockets wait there until they are read, so it has room for a few, such as the blocks of a
/// BDX transfer that arrive back to back.
pub const OT_UDP_RX_BUF_SZ_DEFAULT: usize = 4096;

/// The default number of SRP services in [`OtMatterResources`].
pub const OT_MAX_SRP_RECORDS_DEFAULT: usize = 4;

/// The default size of the SRP buffer in [`OtMatterResources`].
pub const OT_SRP_BUF_SZ_DEFAULT: usize = 512;

/// The default size of the buffer in [`OtMatterResources`] that holds the `openthread`
/// settings before they are persisted.
pub const OT_SETTINGS_BUF_SZ_DEFAULT: usize = 1024;

/// Scratch buffer for all three `OtMdns` loops, which run concurrently and so
/// each carve out a disjoint sub-slice (see `OtMdns::run`):
/// - register: [`MDNS_REGISTER_BUF_SZ`] (builds the local service description)
/// - resolve:  host name + TXT
/// - browse:   instance label + host name + TXT
const OT_MDNS_BUF_SZ: usize = MDNS_REGISTER_BUF_SZ + MDNS_RESOLVE_BUF_SZ + MDNS_BROWSE_BUF_SZ;

/// `buf` region for the register (respond) loop.
const MDNS_REGISTER_BUF_SZ: usize = 256;

/// Upper bound on the Matter services this node publishes at once: the
/// commissionable one (at most one commissioning window is ever open) plus one
/// operational service per commissioned fabric.
const MAX_LOCAL_SERVICES: usize = MAX_FABRICS + 1;
/// `buf` region for the resolve loop: `host name | TXT`.
const MDNS_RESOLVE_HOST_SZ: usize = 64;
const MDNS_RESOLVE_TXT_SZ: usize = 128;
const MDNS_RESOLVE_BUF_SZ: usize = MDNS_RESOLVE_HOST_SZ + MDNS_RESOLVE_TXT_SZ;
/// `buf` region for the browse loop: `instance label | host name | TXT`.
const MDNS_BROWSE_LABEL_SZ: usize = 64;
const MDNS_BROWSE_HOST_SZ: usize = 64;
const MDNS_BROWSE_TXT_SZ: usize = 128;
const MDNS_BROWSE_BUF_SZ: usize = MDNS_BROWSE_LABEL_SZ + MDNS_BROWSE_HOST_SZ + MDNS_BROWSE_TXT_SZ;

/// The most Thread networks a scan reports: the strongest ones.
const MAX_THREAD_SCAN_RESULTS: usize = 5;

/// A struct that holds all the resources required by the OpenThread stack,
/// as used by Matter.
///
/// - `UDP_SOCKETS`: how many UDP sockets can exist at the same time: Matter's, and those
///   the application opens on the native stack
/// - `UDP_RX_BUF_SZ`: the size of the buffer where the received packets of all UDP sockets wait
///   until they are read
/// - `SRP_SVCS`: how many SRP services can be registered at the same time
/// - `SRP_BUF_SZ`: the size of the SRP buffer
/// - `SETTINGS_BUF_SZ`: the size of the buffer that holds the `openthread` settings before
///   they are persisted
pub struct OtMatterResources<
    const UDP_SOCKETS: usize = OT_MAX_UDP_SOCKETS_DEFAULT,
    const UDP_RX_BUF_SZ: usize = OT_UDP_RX_BUF_SZ_DEFAULT,
    const SRP_SVCS: usize = OT_MAX_SRP_RECORDS_DEFAULT,
    const SRP_BUF_SZ: usize = OT_SRP_BUF_SZ_DEFAULT,
    const SETTINGS_BUF_SZ: usize = OT_SETTINGS_BUF_SZ_DEFAULT,
> {
    /// The OpenThread main resources
    pub ot: OtResources,
    /// The OpenThread UDP resources
    pub udp: OtUdpResources<UDP_SOCKETS, UDP_RX_BUF_SZ>,
    /// The OpenThread SRP resources
    pub srp: OtSrpResources<SRP_SVCS, SRP_BUF_SZ>,
    /// The OpenThread `RamSettings` buffer
    pub settings_buf: [u8; SETTINGS_BUF_SZ],
    /// A small buffer for mDNS operations
    pub mdns_buf: [u8; OT_MDNS_BUF_SZ],
    /// The buffer for the results of a Thread network scan
    pub scan_results: OtScanResults,
}

impl<
        const UDP_SOCKETS: usize,
        const UDP_RX_BUF_SZ: usize,
        const SRP_SVCS: usize,
        const SRP_BUF_SZ: usize,
        const SETTINGS_BUF_SZ: usize,
    > OtMatterResources<UDP_SOCKETS, UDP_RX_BUF_SZ, SRP_SVCS, SRP_BUF_SZ, SETTINGS_BUF_SZ>
{
    /// Create a new `OtMatterResources` instance
    pub const fn new() -> Self {
        Self {
            ot: OtResources::new(),
            udp: OtUdpResources::new(),
            srp: OtSrpResources::new(),
            settings_buf: [0; SETTINGS_BUF_SZ],
            mdns_buf: [0; OT_MDNS_BUF_SZ],
            scan_results: OtScanResults::new(),
        }
    }

    /// Return an in-place initializer for `OtMatterResources`
    pub fn init() -> impl Init<Self> {
        init!(Self {
            ot: OtResources::new(),
            udp: OtUdpResources::new(),
            srp: OtSrpResources::new(),
            settings_buf <- zeroed(),
            mdns_buf <- zeroed(),
            scan_results <- OtScanResults::init(),
        })
    }
}

impl<
        const UDP_SOCKETS: usize,
        const UDP_RX_BUF_SZ: usize,
        const SRP_SVCS: usize,
        const SRP_BUF_SZ: usize,
        const SETTINGS_BUF_SZ: usize,
    > Default
    for OtMatterResources<UDP_SOCKETS, UDP_RX_BUF_SZ, SRP_SVCS, SRP_BUF_SZ, SETTINGS_BUF_SZ>
{
    fn default() -> Self {
        Self::new()
    }
}

/// The `openthread` resources of the Matter stack, whatever their sizes: an
/// [`OtMatterResources`], which is the only type implementing it.
pub trait OtMatterResourcesAccess: Embedding + parts::OtMatterParts + 'static {}

impl<
        const UDP_SOCKETS: usize,
        const UDP_RX_BUF_SZ: usize,
        const SRP_SVCS: usize,
        const SRP_BUF_SZ: usize,
        const SETTINGS_BUF_SZ: usize,
    > OtMatterResourcesAccess
    for OtMatterResources<UDP_SOCKETS, UDP_RX_BUF_SZ, SRP_SVCS, SRP_BUF_SZ, SETTINGS_BUF_SZ>
{
}

impl<
        const UDP_SOCKETS: usize,
        const UDP_RX_BUF_SZ: usize,
        const SRP_SVCS: usize,
        const SRP_BUF_SZ: usize,
        const SETTINGS_BUF_SZ: usize,
    > Embedding
    for OtMatterResources<UDP_SOCKETS, UDP_RX_BUF_SZ, SRP_SVCS, SRP_BUF_SZ, SETTINGS_BUF_SZ>
{
    const INIT: Self = Self::new();

    fn init() -> impl Init<Self> {
        Self::init()
    }
}

impl<
        const UDP_SOCKETS: usize,
        const UDP_RX_BUF_SZ: usize,
        const SRP_SVCS: usize,
        const SRP_BUF_SZ: usize,
        const SETTINGS_BUF_SZ: usize,
    > parts::OtMatterParts
    for OtMatterResources<UDP_SOCKETS, UDP_RX_BUF_SZ, SRP_SVCS, SRP_BUF_SZ, SETTINGS_BUF_SZ>
{
    fn parts(&mut self) -> parts::Parts<'_> {
        parts::Parts {
            ot: &mut self.ot,
            options: OtOptions::new().udp(&mut self.udp).srp(&mut self.srp),
            settings_buf: &mut self.settings_buf,
            mdns_buf: &mut self.mdns_buf,
            scan_results: &self.scan_results,
        }
    }
}

/// How the Thread drivers take an [`OtMatterResourcesAccess`] apart, without its sizes. Private, so
/// that only `OtMatterResources` implements [`OtMatterResourcesAccess`].
pub(crate) mod parts {
    use openthread::{OtOptions, OtResources};

    use super::OtScanResults;

    /// The parts of an `OtMatterResources`.
    pub struct Parts<'a> {
        pub ot: &'a mut OtResources,
        /// The UDP and the SRP resources
        pub options: OtOptions<'a>,
        pub settings_buf: &'a mut [u8],
        pub mdns_buf: &'a mut [u8],
        pub scan_results: &'a OtScanResults,
    }

    pub trait OtMatterParts {
        /// Split the resources into their parts.
        fn parts(&mut self) -> Parts<'_>;
    }
}

/// The identity of the native stack of `OtNetStack`: the `OpenThread` instance, for a task
/// that runs with `NetStack::run_native`, e.g. to open TCP sockets on it (see
/// `EmbassyThread::with_tcp`)
pub struct OtStackId;

impl NativeStackId for OtStackId {
    type NativeStack<'a> = OpenThread<'a>;
}

/// An implementation of `NetStack` for `openthread`
pub struct OtNetStack<'d> {
    ot: OpenThread<'d>,
    #[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
    tcp: Option<OtTcpStack<'d>>,
}

impl<'d> OtNetStack<'d> {
    /// Create a new `OtNetStack` instance
    pub const fn new(ot: OpenThread<'d>) -> Self {
        Self {
            ot,
            #[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
            tcp: None,
        }
    }

    /// Create a new `OtNetStack` instance with Matter-over-TCP enabled.
    ///
    /// `ot` has to have TCP resources (`OtOptions::tcp`), of which Matter takes one listener
    /// and two sockets: its connection, and the one an accept holds while it waits for the
    /// next connection.
    #[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
    pub fn new_with_tcp(
        ot: OpenThread<'d>,
        matter_tcp_buffers: &'d OtMatterTcpTransportBuffers,
        tcp_config: &'d TcpConfig,
    ) -> Self {
        Self {
            tcp: Some(OtTcpStack {
                ot: ot.clone(),
                matter_tcp_buffers,
                tcp_config,
            }),
            ot,
        }
    }

    fn bind_socket(&self, addr: &SocketAddr) -> Result<OtNetSocket<'d>, Error> {
        let SocketAddr::V6(addr) = addr else {
            return Err(ErrorCode::NoNetworkInterface.into());
        };

        let socket = UdpSocket::bind(self.ot.clone(), addr).map_err(to_net_error)?;

        Ok(OtNetSocket {
            socket,
            ot: self.ot.clone(),
        })
    }
}

impl<'d> NetStack for OtNetStack<'d> {
    type Socket<'t>
        = OtNetSocket<'d>
    where
        Self: 't;

    fn bind(
        &self,
        addr: SocketAddr,
        _ipv4_interface: Ipv4Addr,
        _ipv6_interface: u32,
    ) -> impl Future<Output = Result<Self::Socket<'_>, Error>> {
        ready(self.bind_socket(&addr))
    }

    #[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
    fn tcp(&self) -> Option<impl NetTcpStack + '_> {
        self.tcp.as_ref()
    }

    fn run_native<T, O>(&self, task: T) -> impl Future<Output = Option<O>>
    where
        T: for<'a> NativeTask<'a, Output = O>,
        O: MaybeSend,
    {
        let run = OtStackId::downcast::<<T as NativeTask<'_>>::StackId>(self.ot.clone())
            .ok()
            .map(|ot| task.run(ot));

        async move {
            match run {
                Some(run) => Some(run.await),
                None => None,
            }
        }
    }
}

/// The UDP socket of `OtNetStack`
pub struct OtNetSocket<'d> {
    socket: UdpSocket<'d>,
    ot: OpenThread<'d>,
}

impl NetSocket for OtNetSocket<'_> {
    type Send<'a>
        = &'a Self
    where
        Self: 'a;

    type Receive<'a>
        = &'a Self
    where
        Self: 'a;

    type Multicast<'a>
        = &'a Self
    where
        Self: 'a;

    fn split(&mut self) -> (Self::Send<'_>, Self::Receive<'_>, Self::Multicast<'_>) {
        (&*self, &*self, &*self)
    }
}

impl NetworkSend for &OtNetSocket<'_> {
    async fn send_to(&mut self, data: &[u8], addr: Address) -> Result<(), Error> {
        let Some(SocketAddr::V6(addr)) = addr.udp() else {
            return Err(ErrorCode::NoNetworkInterface.into());
        };

        self.socket
            .send(data, None, &addr)
            .await
            .map_err(to_net_error)
    }
}

impl NetworkReceive for &OtNetSocket<'_> {
    async fn wait_available(&mut self) -> Result<(), Error> {
        self.socket
            .wait_recv_available()
            .await
            .map_err(to_net_error)
    }

    async fn recv_from(&mut self, buffer: &mut [u8]) -> Result<(usize, Address), Error> {
        let (len, _, addr) = self.socket.recv(buffer).await.map_err(to_net_error)?;

        Ok((len, Address::Udp(SocketAddr::V6(addr))))
    }
}

impl NetworkMulticast for &OtNetSocket<'_> {
    fn join(&mut self, addr: IpAddr) -> impl Future<Output = Result<(), Error>> {
        ready(match addr {
            IpAddr::V6(addr) => self.ot.join_multicast(addr).map_err(to_net_error),
            // Thread has no IPv4
            IpAddr::V4(_) => Ok(()),
        })
    }

    fn leave(&mut self, addr: IpAddr) -> impl Future<Output = Result<(), Error>> {
        ready(match addr {
            IpAddr::V6(addr) => self.ot.leave_multicast(addr).map_err(to_net_error),
            IpAddr::V4(_) => Ok(()),
        })
    }
}

/// Caller-owned Matter TCP frame and slot buffers for [`OtNetStack`].
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub type OtMatterTcpTransportBuffers =
    TcpNetworkBuffers<{ MAX_RX_BUF_SIZE }, 1, { MAX_RX_BUF_SIZE + FRAME_HDR_LEN }>;

/// An implementation of `NetTcpStack` for `openthread`.
///
/// The TCP of OpenThread has a fixed keep-alive, which probes a connection only after it has
/// been idle for two hours, so the keep-alive of `TcpConfig` is not applied; its idle timeout
/// can close idle connections sooner.
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub struct OtTcpStack<'a> {
    ot: OpenThread<'a>,
    matter_tcp_buffers: &'a OtMatterTcpTransportBuffers,
    tcp_config: &'a TcpConfig,
}

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl<'a> NetTcpStack for OtTcpStack<'a> {
    type Tcp<'t>
        = TcpNetwork<'a, OtTcpListener<'a>, { MAX_RX_BUF_SIZE }, 1>
    where
        Self: 't;

    fn bind(&self, addr: SocketAddr) -> impl Future<Output = Result<Self::Tcp<'_>, Error>> {
        ready(
            OtTcpListener::bind(self.ot.clone(), &addr).and_then(|listener| {
                TcpNetwork::new(listener, self.matter_tcp_buffers, self.tcp_config)
            }),
        )
    }
}

/// The Matter-over-TCP listener of `OtNetStack`.
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub struct OtTcpListener<'a>(TcpListener<'a>);

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl<'a> OtTcpListener<'a> {
    fn bind(ot: OpenThread<'a>, addr: &SocketAddr) -> Result<Self, Error> {
        let SocketAddr::V6(addr) = addr else {
            return Err(ErrorCode::NoNetworkInterface.into());
        };

        TcpListener::bind(ot, addr).map(Self).map_err(to_net_error)
    }
}

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl<'a> TcpNetworkSockets for OtTcpListener<'a> {
    type Socket = OtTcpSocket<'a>;

    async fn accept(&self) -> Result<(SocketAddr, Self::Socket), Error> {
        let (socket, addr) = self.0.accept().await.map_err(to_net_error)?;

        Ok((SocketAddr::V6(addr), OtTcpSocket(socket)))
    }
}

/// The TCP stream socket of `OtNetStack`.
///
/// Dropping it resets the connection right away, so it keeps the default `abort`.
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub struct OtTcpSocket<'a>(TcpSocket<'a>);

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl<'d> TcpNetworkSocket for OtTcpSocket<'d> {
    type Read<'a>
        = OtTcpReader<'a, 'd>
    where
        Self: 'a;

    type Write<'a>
        = OtTcpWriter<'a, 'd>
    where
        Self: 'a;

    fn split(&mut self) -> (Self::Read<'_>, Self::Write<'_>) {
        (OtTcpReader(&self.0), OtTcpWriter(&self.0))
    }

    async fn close(&mut self) -> Result<(), Error> {
        self.0.close().await.map_err(to_net_error)
    }
}

/// Readable half of `OtTcpSocket`.
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub struct OtTcpReader<'a, 'd>(&'a TcpSocket<'d>);

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl TcpNetworkRead for OtTcpReader<'_, '_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        self.0.read(buf).await.map_err(to_net_error)
    }
}

/// Writable half of `OtTcpSocket`.
#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
pub struct OtTcpWriter<'a, 'd>(&'a TcpSocket<'d>);

#[cfg(all(feature = "_matter-tcp", feature = "openthread-tcp"))]
impl TcpNetworkWrite for OtTcpWriter<'_, '_> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        self.0.write(buf).await.map_err(to_net_error)
    }
}

/// A `NetifDiag` anf `NetChangeNotif` traits implementation for `openthread`
pub struct OtNetif<'d>(OpenThread<'d>);

impl<'d> OtNetif<'d> {
    /// Create a new `OtNetif` instance
    pub const fn new(ot: OpenThread<'d>) -> Self {
        Self(ot)
    }
}

impl NetifDiag for OtNetif<'_> {
    fn netifs(&self, f: &mut dyn FnMut(&NetifInfo) -> Result<(), Error>) -> Result<(), Error> {
        let status = self.0.net_status();

        let mut addrs = Vec::<_, 6>::new();

        let _ = self.0.ipv6_addrs(|addr| {
            if let Some((addr, _)) = addr {
                if addrs.len() < addrs.capacity() {
                    unwrap!(addrs.push(addr));
                }
            }

            Ok(())
        }); // TODO

        f(&NetifInfo {
            name: "ot",
            operational: status.ip6_enabled && status.role.is_connected(),
            offprem_svc_reachable_ipv4: None,
            offprem_svc_reachable_ipv6: None,
            hw_addr: &self.0.ext_address().to_be_bytes(),
            ipv4_addrs: &[],
            ipv6_addrs: &addrs,
            netif_type: InterfaceTypeEnum::Thread,
            netif_index: 0, // Not used with OT
        })?;

        Ok(())
    }
}

impl NetChangeNotif for OtNetif<'_> {
    async fn wait_changed(&self) {
        self.0.wait_changed().await
    }
}

/// The buffer the Thread network scan of [`OtNetCtl`] collects its results in:
/// the strongest answer of each network, for the strongest networks.
///
/// Kept with the resources rather than in the scan's future, which the
/// commissioning invoke path would otherwise carry.
pub struct OtScanResults {
    results: Mutex<Vec<ThreadScanResult, MAX_THREAD_SCAN_RESULTS>>,
}

impl OtScanResults {
    /// Create a new `OtScanResults` instance
    pub const fn new() -> Self {
        Self {
            results: Mutex::new(Vec::new()),
        }
    }

    /// Return an in-place initializer for `OtScanResults`
    pub fn init() -> impl Init<Self> {
        init!(Self {
            results <- Mutex::init(Vec::init()),
        })
    }
}

impl Default for OtScanResults {
    fn default() -> Self {
        Self::new()
    }
}

/// A Thread network found by a scan, kept until the scan is complete.
#[derive(Clone)]
struct ThreadScanResult {
    pan_id: u16,
    ext_pan_id: u64,
    network_name: String<16>,
    channel: u8,
    version: u8,
    ext_addr: [u8; 8],
    rssi: i8,
    lqi: u8,
}

impl ThreadScanResult {
    /// Add `result` to `results` unless a stronger answer of its network is
    /// in, or `results` is full of stronger networks.
    fn keep_strongest<const N: usize>(results: &mut Vec<Self, N>, result: Self) {
        if let Some(known) = results
            .iter_mut()
            .find(|known| known.pan_id == result.pan_id && known.ext_pan_id == result.ext_pan_id)
        {
            if result.rssi > known.rssi {
                *known = result;
            }
        } else if let Err(result) = results.push(result) {
            if let Some(weakest) = results.iter_mut().min_by_key(|known| known.rssi) {
                if result.rssi > weakest.rssi {
                    *weakest = result;
                }
            }
        }
    }
}

impl From<&openthread::ScanResult<'_>> for ThreadScanResult {
    fn from(result: &openthread::ScanResult<'_>) -> Self {
        let mut network_name = String::new();
        // A Thread network name has at most 16 bytes
        let _ = network_name.push_str(result.network_name);

        Self {
            pan_id: result.pan_id,
            ext_pan_id: result.extended_pan_id,
            network_name,
            channel: result.channel,
            version: result.version,
            ext_addr: result.ext_address.to_be_bytes(),
            rssi: result.rssi,
            lqi: result.lqi,
        }
    }
}

/// A `NetCtl`, `NetChangeNotif`, `WirelessDiag` and `ThreadDiag` traits implementation for `openthread`
pub struct OtNetCtl<'a>(OpenThread<'a>, &'a OtScanResults);

impl<'a> OtNetCtl<'a> {
    /// Create a new instance of the `OtNetCtl` type, collecting the results
    /// of its network scans in `scan_results`.
    pub fn new(ot: OpenThread<'a>, scan_results: &'a OtScanResults) -> Self {
        Self(ot, scan_results)
    }
}

impl NetCtl for OtNetCtl<'_> {
    fn net_type(&self) -> NetworkType {
        NetworkType::Thread
    }

    async fn scan<F>(&self, network: Option<&[u8]>, mut f: F) -> Result<(), NetCtlError>
    where
        F: FnMut(&NetworkScanInfo) -> Result<(), Error>,
    {
        info!("Thread scan request");

        // An MLE Discovery scan, as a beacon scan finds no network names. Every
        // router of a network answers it, so only the strongest answer of each
        // network is kept, and only the strongest networks when they do not fit
        let results = &self.1.results;

        results.lock(|results| results.clear());

        self.0
            .discover(Channels::all(), |scan_result| {
                let Some(scan_result) = scan_result else {
                    debug!("Thread scan reported as complete");
                    return;
                };

                if network
                    .map(|id| id == scan_result.extended_pan_id.to_be_bytes())
                    .unwrap_or(true)
                {
                    results.lock(|results| {
                        ThreadScanResult::keep_strongest(results, scan_result.into())
                    });
                }
            })
            .await
            .map_err(to_net_matter_err)?;

        // Strongest first
        let count = results.lock(|results| {
            results.sort_unstable_by_key(|result| core::cmp::Reverse(result.rssi));
            results.len()
        });

        // Each result is copied out, so that `f` runs without the lock held
        for index in 0..count {
            let Some(result) = results.lock(|results| results.get(index).cloned()) else {
                break;
            };

            info!(
                "Found Thread network: {:?}",
                Bytes(&result.ext_pan_id.to_be_bytes())
            );

            f(&NetworkScanInfo::Thread {
                pan_id: result.pan_id,
                ext_pan_id: result.ext_pan_id,
                network_name: result.network_name.as_str(),
                channel: result.channel as _,
                version: result.version,
                ext_addr: &result.ext_addr,
                rssi: result.rssi,
                lqi: result.lqi,
            })?;
        }

        info!("Thread scan complete");

        Ok(())
    }

    async fn connect(&self, creds: &WirelessCreds<'_>) -> Result<(), NetCtlError> {
        let WirelessCreds::Thread { dataset_tlv } = creds else {
            return Err(NetCtlError::Other(ErrorCode::InvalidAction.into()));
        };

        // Longer than OpenThread's restore of a role saved before a reboot (`NetworkInfo` is
        // persisted): a node saved as Leader or Router sends up to 6 multicast Link Requests
        // ~5 s apart and waits 2 s more (~35 s at worst) before it falls back to a normal
        // attach. A shorter timeout disables Thread mid-restore, the next attempt starts the
        // restore over, and a node that was once the Leader of a partition of its own never
        // re-attaches.
        const TIMEOUT_SECS: u64 = 60;

        let _ = self.0.enable_thread(false);

        // NOTE: Printing the dataset is a security issue, but we do it for now for debugging purposes
        // (i.e. for running some of the pseudo-eth examples the user needs the Thread network dataset)
        info!(
            "Connecting to Thread network, dataset: {:x}",
            Bytes(dataset_tlv)
        );

        self.0
            .set_active_dataset_tlv(dataset_tlv)
            .map_err(to_net_matter_err)?;

        self.0.enable_thread(true).map_err(to_net_matter_err)?;

        let now = Instant::now();

        while !self.0.net_status().role.is_connected() {
            if now.elapsed().as_secs() > TIMEOUT_SECS {
                let _ = self.0.enable_thread(false);

                return Err(NetCtlError::OtherConnectionFailure);
            }

            select(self.0.wait_changed(), Timer::after(Duration::from_secs(1))).await;
        }

        Ok(())
    }
}

impl NetChangeNotif for OtNetCtl<'_> {
    async fn wait_changed(&self) {
        self.0.wait_changed().await
    }
}

impl WirelessDiag for OtNetCtl<'_> {
    fn connected(&self) -> Result<bool, Error> {
        let status = self.0.net_status();

        Ok(status.role.is_connected())
    }
}

impl OtNetCtl<'_> {
    /// Whether the stack currently has a committed Active Operational Dataset.
    ///
    /// Most scalar diagnostics attributes are `null` (i.e. `None`) when the node
    /// is not commissioned onto a Thread network. Per the Matter spec and the
    /// connectedhomeip reference implementation, `RoutingRole` is the exception:
    /// the stack reports a valid role even while disabled or detached.
    fn is_commissioned(&self) -> bool {
        self.0.is_commissioned()
    }

    /// Map the `Child` device role to the Matter routing role.
    ///
    /// A sleepy child (receiver off when idle) is a `SleepyEndDevice`. A child
    /// that keeps its receiver on is an `EndDevice`, unless it is also
    /// router-eligible, in which case it is a `REED` (Router-Eligible End
    /// Device). Router eligibility is an FTD-only concept (`otThreadIsRouterEligible`),
    /// so on a Minimal Thread Device the `REED` distinction never applies.
    fn child_routing_role(&self) -> RoutingRoleEnum {
        if !self.0.rx_on_when_idle() {
            return RoutingRoleEnum::SleepyEndDevice;
        }

        #[cfg(feature = "openthread-ftd")]
        if self.0.router_eligible() {
            return RoutingRoleEnum::REED;
        }

        RoutingRoleEnum::EndDevice
    }
}

impl ThreadDiag for OtNetCtl<'_> {
    fn channel(&self) -> Result<Option<u16>, Error> {
        Ok(self.is_commissioned().then(|| self.0.channel() as u16))
    }

    fn routing_role(&self) -> Result<Option<RoutingRoleEnum>, Error> {
        // Not null even when not commissioned: OpenThread reports a valid role.
        let role = match self.0.device_role() {
            openthread::DeviceRole::Disabled => RoutingRoleEnum::Unspecified,
            openthread::DeviceRole::Detached => RoutingRoleEnum::Unassigned,
            openthread::DeviceRole::Child => self.child_routing_role(),
            openthread::DeviceRole::Router => RoutingRoleEnum::Router,
            openthread::DeviceRole::Leader => RoutingRoleEnum::Leader,
            openthread::DeviceRole::Other(_) => RoutingRoleEnum::Unspecified,
        };

        Ok(Some(role))
    }

    fn network_name(
        &self,
        f: &mut dyn FnMut(Option<&str>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        if self.is_commissioned() {
            self.0.network_name(|name| f(Some(name)))
        } else {
            f(None)
        }
    }

    fn pan_id(&self) -> Result<Option<u16>, Error> {
        Ok(self.is_commissioned().then(|| self.0.pan_id()))
    }

    fn extended_pan_id(&self) -> Result<Option<u64>, Error> {
        // `net_status()` already returns the extended PAN ID only when connected.
        Ok(self.0.net_status().ext_pan_id)
    }

    fn mesh_local_prefix(
        &self,
        f: &mut dyn FnMut(Option<&[u8]>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        if self.is_commissioned() {
            // Matter encodes the mesh-local prefix as a length-prefixed octstr:
            // a leading bit-length byte (the prefix is always a /64) followed by
            // the 8 prefix bytes.
            let prefix = self.0.mesh_local_prefix();
            let mut buf = [0u8; 9];
            buf[0] = 64;
            buf[1..].copy_from_slice(&prefix);
            f(Some(&buf))
        } else {
            f(None)
        }
    }

    fn neighbor_table(
        &self,
        f: &mut dyn FnMut(&NeighborTable) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let mut result = Ok(());

        self.0.neighbor_table(|info| {
            if result.is_err() {
                return;
            }

            let entry = NeighborTable {
                ext_address: info.ext_address,
                age: info.age,
                rloc16: info.rloc16,
                link_frame_counter: info.link_frame_counter,
                mle_frame_counter: info.mle_frame_counter,
                lqi: info.link_quality_in,
                average_rssi: info.average_rssi,
                last_rssi: info.last_rssi,
                frame_error_rate: info.frame_error_rate,
                message_error_rate: info.message_error_rate,
                rx_on_when_idle: info.rx_on_when_idle,
                full_thread_device: info.full_thread_device,
                full_network_data: info.full_network_data,
                is_child: info.is_child,
            };

            result = f(&entry);
        });

        result
    }

    fn route_table(
        &self,
        f: &mut dyn FnMut(&RouteTable) -> Result<(), Error>,
    ) -> Result<(), Error> {
        // On a Full Thread Device (`openthread-ftd`), `OpenThread::route_table`
        // iterates the full router table; on a Minimal Thread Device it yields a
        // single entry for this node's parent (or none, if not attached). Either
        // way an empty list is a valid response per the spec.
        let mut result = Ok(());

        self.0.route_table(|info| {
            if result.is_err() {
                return;
            }

            let entry = RouteTable {
                ext_address: info.ext_address,
                rloc16: info.rloc16,
                router_id: info.router_id,
                next_hop: info.next_hop,
                path_cost: info.path_cost,
                lqi_in: info.lqi_in,
                lqi_out: info.lqi_out,
                age: info.age,
                allocated: info.allocated,
                link_established: info.link_established,
            };

            result = f(&entry);
        });

        result
    }

    fn partition_id(&self) -> Result<Option<u32>, Error> {
        Ok(self.is_commissioned().then(|| self.0.partition_id()))
    }

    fn weighting(&self) -> Result<Option<u16>, Error> {
        Ok(self
            .is_commissioned()
            .then(|| self.0.leader_weight() as u16))
    }

    fn data_version(&self) -> Result<Option<u16>, Error> {
        Ok(self
            .is_commissioned()
            .then(|| self.0.net_data_version() as u16))
    }

    fn stable_data_version(&self) -> Result<Option<u16>, Error> {
        Ok(self
            .is_commissioned()
            .then(|| self.0.net_data_stable_version() as u16))
    }

    fn leader_router_id(&self) -> Result<Option<u8>, Error> {
        Ok(self.is_commissioned().then(|| self.0.leader_router_id()))
    }

    fn ext_address(&self) -> Result<Option<u64>, Error> {
        Ok(self.is_commissioned().then(|| self.0.ext_address()))
    }

    fn rloc_16(&self) -> Result<Option<u16>, Error> {
        Ok(self.is_commissioned().then(|| self.0.rloc16()))
    }

    fn security_policy(&self) -> Result<Option<SecurityPolicy>, Error> {
        let Some(diag) = self.0.active_dataset_diag() else {
            return Ok(None);
        };

        Ok(diag.security_policy.map(|sp| SecurityPolicy {
            rotation_time: sp.rotation_time,
            flags: security_policy_flags(&sp),
        }))
    }

    fn channel_page0_mask(
        &self,
        f: &mut dyn FnMut(Option<&[u8]>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let mask = self
            .0
            .active_dataset_diag()
            .and_then(|diag| diag.channel_mask);

        if let Some(mask) = mask {
            // Matter encodes the channel mask as an octstr where, within each
            // byte, the most-significant bit is the lowest channel. This is the
            // bit-reversal of OpenThread's `u32` mask (where bit 0 = channel 0),
            // serialized big-endian.
            let reversed = mask.reverse_bits();
            f(Some(&reversed.to_be_bytes()))
        } else {
            f(None)
        }
    }

    fn operational_dataset_components(
        &self,
        f: &mut dyn FnMut(Option<&OperationalDatasetComponents>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let Some(diag) = self.0.active_dataset_diag() else {
            return f(None);
        };

        let c = diag.components;
        let components = OperationalDatasetComponents {
            active_timestamp_present: c.active_timestamp_present,
            pending_timestamp_present: c.pending_timestamp_present,
            master_key_present: c.network_key_present,
            network_name_present: c.network_name_present,
            extended_pan_id_present: c.extended_pan_id_present,
            mesh_local_prefix_present: c.mesh_local_prefix_present,
            delay_present: c.delay_present,
            pan_id_present: c.pan_id_present,
            channel_present: c.channel_present,
            pskc_present: c.pskc_present,
            security_policy_present: c.security_policy_present,
            channel_mask_present: c.channel_mask_present,
        };

        f(Some(&components))
    }

    fn active_network_faults_list(
        &self,
        _f: &mut dyn FnMut(NetworkFaultEnum) -> Result<(), Error>,
    ) -> Result<(), Error> {
        // OpenThread does not track Matter network faults; the reference
        // implementation (connectedhomeip) likewise always reports an empty list.
        Ok(())
    }

    fn mac_counters(
        &self,
        f: &mut dyn FnMut(Option<&MacCounters>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let c = self.0.mac_counters();

        f(Some(&MacCounters {
            tx_total_count: c.tx_total,
            tx_unicast_count: c.tx_unicast,
            tx_broadcast_count: c.tx_broadcast,
            tx_ack_requested_count: c.tx_ack_requested,
            tx_acked_count: c.tx_acked,
            tx_no_ack_requested_count: c.tx_no_ack_requested,
            tx_data_count: c.tx_data,
            tx_data_poll_count: c.tx_data_poll,
            tx_beacon_count: c.tx_beacon,
            tx_beacon_request_count: c.tx_beacon_request,
            tx_other_count: c.tx_other,
            tx_retry_count: c.tx_retry,
            tx_direct_max_retry_expiry_count: Some(c.tx_direct_max_retry_expiry),
            tx_indirect_max_retry_expiry_count: Some(c.tx_indirect_max_retry_expiry),
            tx_err_cca_count: c.tx_err_cca,
            tx_err_abort_count: c.tx_err_abort,
            tx_err_busy_channel_count: c.tx_err_busy_channel,
            rx_total_count: c.rx_total,
            rx_unicast_count: c.rx_unicast,
            rx_broadcast_count: c.rx_broadcast,
            rx_data_count: c.rx_data,
            rx_data_poll_count: c.rx_data_poll,
            rx_beacon_count: c.rx_beacon,
            rx_beacon_request_count: c.rx_beacon_request,
            rx_other_count: c.rx_other,
            rx_address_filtered_count: c.rx_address_filtered,
            rx_dest_addr_filtered_count: c.rx_dest_addr_filtered,
            rx_duplicated_count: c.rx_duplicated,
            rx_err_no_frame_count: c.rx_err_no_frame,
            rx_err_unknown_neighbor_count: c.rx_err_unknown_neighbor,
            rx_err_invalid_src_addr_count: c.rx_err_invalid_src_addr,
            rx_err_sec_count: c.rx_err_sec,
            rx_err_fcs_count: c.rx_err_fcs,
            rx_err_other_count: c.rx_err_other,
        }))
    }

    fn mle_counters(
        &self,
        f: &mut dyn FnMut(Option<&MleCounters>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let c = self.0.mle_counters();

        f(Some(&MleCounters {
            detached_role_count: c.detached_role,
            child_role_count: c.child_role,
            router_role_count: c.router_role,
            leader_role_count: c.leader_role,
            attach_attempt_count: c.attach_attempts,
            partition_id_change_count: c.partition_id_changes,
            better_partition_attach_attempt_count: c.better_partition_attach_attempts,
            parent_change_count: c.parent_changes,
        }))
    }

    fn active_timestamp(&self) -> Result<Option<u64>, Error> {
        Ok(self
            .0
            .active_dataset_diag()
            .and_then(|diag| diag.active_timestamp)
            .map(|timestamp| dataset_timestamp(&timestamp)))
    }

    fn pending_timestamp(&self) -> Result<Option<u64>, Error> {
        Ok(self
            .0
            .pending_dataset_diag()
            .and_then(|diag| diag.pending_timestamp)
            .map(|timestamp| dataset_timestamp(&timestamp)))
    }

    fn delay(&self) -> Result<Option<u32>, Error> {
        Ok(self.0.pending_dataset_diag().and_then(|diag| diag.delay))
    }
}

/// A Thread dataset timestamp as the 64-bit value of its TLV: seconds, ticks and the authoritative bit
fn dataset_timestamp(timestamp: &openthread::ThreadTimestamp) -> u64 {
    (timestamp.seconds << 16) | ((timestamp.ticks as u64) << 1) | timestamp.authoritative as u64
}

/// Pack an `openthread::SecurityPolicy`'s boolean flags into the Matter
/// `SecurityPolicy.Flags` bitmap (a `uint16`).
///
/// Bit layout (LSB first), matching the Thread Security Policy bitfield order
/// used by OpenThread / connectedhomeip:
/// - bit 0: ObtainNetworkKey
/// - bit 1: NativeCommissioning
/// - bit 2: Routers
/// - bit 3: ExternalCommissioning
/// - bit 4: CommercialCommissioning
/// - bit 5: AutonomousEnrollment
/// - bit 6: NetworkKeyProvisioning
/// - bit 7: TobleLink
/// - bit 8: NonCcmRouters
/// - bits 9..=11: VersionThresholdForRouting
fn security_policy_flags(sp: &openthread::SecurityPolicy) -> u16 {
    let mut flags = 0u16;
    let mut set = |cond: bool, bit: u16| {
        if cond {
            flags |= 1 << bit;
        }
    };

    set(sp.obtain_network_key_enabled, 0);
    set(sp.native_commissioning_enabled, 1);
    set(sp.routers_enabled, 2);
    set(sp.external_commissioning_enabled, 3);
    set(sp.commercial_commissioning_enabled, 4);
    set(sp.autonomous_enrollment_enabled, 5);
    set(sp.network_key_provisioning_enabled, 6);
    set(sp.toble_link_enabled, 7);
    set(sp.non_ccm_routers_enabled, 8);

    flags |= ((sp.version_threshold_for_routing as u16) & 0x7) << 9;

    flags
}

/// An mDNS trait implementation for `openthread` using Thread SRP
///
/// The SRP host name is the node's Thread extended address, in hexadecimal.
/// OpenThread picks this address at random and keeps it in its settings,
/// together with the key it signs the SRP updates with. So the name stays the
/// same across restarts, and changes together with the key when the settings
/// are erased. The SRP server reserves a name for the key that registered it
/// until the key lease ends, 14 days by default, so a name that stayed the same
/// while the key changed would be refused until then.
pub struct OtMdns<'a, 'd> {
    ot: OpenThread<'d>,
    buf: &'a mut [u8],
}

impl<'a, 'd> OtMdns<'a, 'd> {
    /// Create a new `OtMdns` instance
    pub const fn new(ot: OpenThread<'d>, buf: &'a mut [u8]) -> Self {
        Self { ot, buf }
    }

    /// Run the `OtMdns` instance.
    ///
    /// This concurrently drives the three mDNS use cases that Matter needs, all
    /// on top of OpenThread's SRP client + DNS client (which talk to the SRP /
    /// DNS-SD server on the Thread Border Router):
    /// - **respond**: register this node's own Matter service(s) via SRP, so other
    ///   nodes can discover/resolve it;
    /// - **resolve**: resolve a specific remote Matter service (operational or
    ///   commissionable) to an address, on demand;
    /// - **browse**: enumerate commissionable nodes matching a filter, on demand.
    ///
    /// The resolve/browse requests are placed by `rs-matter` into a shared
    /// rendezvous, taken through an `MdnsResponder` (see
    /// `Transport::mdns_responder`); the answers are deposited back via
    /// `try_deposit_mdns_resolve` / `try_deposit_mdns_browse`.
    pub async fn run(&mut self, matter: &Matter<'_>) -> Result<(), OtError> {
        // Split borrows up front so the three loops don't alias `self`: the
        // loops share the `OpenThread` instance, and each owns a disjoint
        // sub-slice of the single shared `buf` (no per-loop on-stack scratch).
        let (register_buf, rest) = self.buf.split_at_mut(MDNS_REGISTER_BUF_SZ);
        let (resolve_buf, browse_buf) = rest.split_at_mut(MDNS_RESOLVE_BUF_SZ);

        let register = Self::run_register(&self.ot, register_buf, matter);
        let serve = Self::run_serve(&self.ot, resolve_buf, browse_buf, matter);

        let mut register = core::pin::pin!(register);
        let mut serve = core::pin::pin!(serve);

        select(&mut register, &mut serve).coalesce().await
    }

    /// Serve the resolve and browse requests while the SRP client has a
    /// server: that is the one the DNS client queries.
    async fn run_serve(
        ot: &OpenThread<'_>,
        resolve_buf: &mut [u8],
        browse_buf: &mut [u8],
        matter: &Matter<'_>,
    ) -> Result<(), OtError> {
        loop {
            Self::wait_srp_server(ot, true).await?;

            let responder = matter.transport().mdns_responder();

            let resolve = Self::run_resolve(ot, &mut *resolve_buf, &responder, matter);
            let browse = Self::run_browse(ot, &mut *browse_buf, &responder, matter);
            let lost = Self::wait_srp_server(ot, false);

            let mut resolve = core::pin::pin!(resolve);
            let mut browse = core::pin::pin!(browse);
            let mut lost = core::pin::pin!(lost);

            select3(&mut resolve, &mut browse, &mut lost)
                .coalesce()
                .await?;
        }
    }

    /// Wait until the SRP client has a server (`present`), or no longer has one.
    async fn wait_srp_server(ot: &OpenThread<'_>, present: bool) -> Result<(), OtError> {
        while ot.srp_server_addr()?.is_some() != present {
            ot.srp_wait_changed().await;
        }

        Ok(())
    }

    /// The **respond** loop: (re-)register this node's own Matter mDNS service(s)
    /// with the SRP server whenever they change.
    async fn run_register(
        ot: &OpenThread<'_>,
        buf: &mut [u8],
        matter: &Matter<'_>,
    ) -> Result<(), OtError> {
        loop {
            // TODO: Not very efficient to remove and re-add everything

            let addr = ot.ext_address().to_be_bytes();

            let mut hostname = String::<16>::new();
            unwrap!(
                write!(
                    hostname,
                    "{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}",
                    addr[0], addr[1], addr[2], addr[3], addr[4], addr[5], addr[6], addr[7]
                ),
                "Unreachable"
            );

            // Reset the SRP client's local registration state before
            // (re-)registering below.
            //
            // We use an *immediate* clear (`otSrpClientClearHostAndServices`)
            // rather than a graceful, server-side removal. A graceful removal
            // (`srp_remove_all(false)`) schedules an unregister update to the SRP
            // server and only completes once the server acks the host into the
            // `REMOVED` state. But right after (re-)attaching, the host we just
            // configured was never actually registered with the server this run,
            // so that ack never arrives and `srp_is_empty()` would spin forever.
            // An immediate clear resets the local client state synchronously
            // (host name + service slots), which is all we need: re-registering
            // with the same (persisted) ECDSA key overwrites any record a prior
            // boot left on the server, and stale server records otherwise expire
            // by lease.
            ot.srp_remove_all(true)?;

            debug_assert!(ot.srp_is_empty()?);

            ot.srp_set_conf(&SrpConf {
                host_name: hostname.as_str(),
                ..Default::default()
            })?;

            info!("Registered SRP host {}", hostname);

            let buf = &mut *buf;

            // `Matter::mdns_services` invokes its closure with the `Matter` state
            // locked, and `MatterLocalService::service` reads that same state back
            // (for the ICD TXT keys) - so expanding a service inside the closure
            // panics on a re-entrant lock. Collect the published services first,
            // then expand and register them with the lock released.
            let mut services = Vec::<MatterLocalService, MAX_LOCAL_SERVICES>::new();

            unwrap!(matter.mdns_services(|matter_service| {
                unwrap!(services.push(matter_service));

                Ok(())
            }));

            for matter_service in &services {
                let (service, _) = unwrap!(matter_service.service(matter, &mut *buf));
                let service = core::mem::ManuallyDrop::new(service);

                // TODO:
                // Remove `ManuallyDrop` by removing the `'a` lifetime from the signature of the function below:
                // pub fn srp_add_service<'a, SI, TI>(&self, service: &'a SrpService<'a, SI, TI>)
                //                                                      ^- remove this lifetime

                let srp_service = core::mem::ManuallyDrop::new(SrpService {
                    name: service.service_protocol,
                    instance_name: service.name,
                    port: service.port,
                    subtype_labels: service.service_subtypes.clone(),
                    txt_entries: service.txt_kvs.clone().map(|(k, v)| (k, v.as_bytes())),
                    priority: 0,
                    weight: 0,
                    lease_secs: 0,
                    key_lease_secs: 0,
                });

                unwrap!(ot.srp_add_service(&srp_service)); // TODO

                info!("Added service {:?}", matter_service);
            }

            matter.transport().wait_mdns().await;
        }
    }

    /// The **resolve** loop: wait for `rs-matter` to request resolution of a
    /// specific remote Matter service, resolve it via the OpenThread DNS client,
    /// and deposit the answer back.
    async fn run_resolve(
        ot: &OpenThread<'_>,
        buf: &mut [u8],
        responder: &MdnsResponder<'_>,
        matter: &Matter<'_>,
    ) -> Result<(), OtError> {
        // Partition the resolve region into `host name | TXT` scratch.
        let (host_buf, txt_buf) = buf.split_at_mut(MDNS_RESOLVE_HOST_SZ);

        loop {
            let service = responder.wait_resolve_request().await;

            // The instance label and DNS-SD service type to query. OpenThread's
            // DNS client is a unicast resolver against the BR's DNS-SD server,
            // which serves the Thread domain `default.service.arpa` (NOT mDNS
            // `local`).
            let mut label = String::<33>::new();
            let service_name = match service {
                MatterRemoteService::Operational {
                    compressed_fabric_id,
                    node_id,
                } => {
                    let _ = write!(label, "{compressed_fabric_id:016X}-{node_id:016X}");
                    "_matter._tcp.default.service.arpa"
                }
                MatterRemoteService::Commissionable { id } => {
                    let _ = write!(label, "{id:016X}");
                    "_matterc._udp.default.service.arpa"
                }
            };

            // The deposited instance name must match what `rs-matter` expects,
            // i.e. the mDNS `.local` form (see `MatterRemoteService::instance_name`),
            // NOT the `default.service.arpa` name we actually queried.
            let mut instance_name = String::<128>::new();
            service.instance_name(&mut instance_name);

            let result = ot
                .dns_resolve_service_and_host_address(
                    label.as_str(),
                    service_name,
                    None,
                    |response| {
                        let DnsResponse::Service(response) = response else {
                            return;
                        };

                        let Ok(info) = response.service_info(&mut *host_buf, &mut *txt_buf) else {
                            return;
                        };

                        let Some(addr) = info.host_address else {
                            // No address resolved; nothing useful to deposit.
                            return;
                        };

                        matter.transport().try_deposit_mdns_resolve(
                            &MdnsRemoteService {
                                instance_name: DottedName(instance_name.as_str()),
                                port: Some(info.port),
                                addrs: core::iter::once(IpAddr::V6(addr)),
                                txt: MdnsTxt::new(info.txt_data.unwrap_or(&[])),
                                scope_id: 0,
                            },
                            // The OpenThread DNS client resolves via the SRP server,
                            // so no on-link vs off-link scoring of the answers
                            &[],
                        );
                    },
                )
                .await;

            if let Err(e) = result {
                warn!("mDNS resolve query failed: {:?}", e);
            }
        }
    }

    /// The **browse** loop: wait for `rs-matter` to request a commissionable
    /// browse, enumerate matching nodes via the OpenThread DNS client, and
    /// deposit the answers back.
    async fn run_browse(
        ot: &OpenThread<'_>,
        buf: &mut [u8],
        responder: &MdnsResponder<'_>,
        matter: &Matter<'_>,
    ) -> Result<(), OtError> {
        // Partition the browse region into `instance label | host name | TXT`.
        let (label_buf, rest) = buf.split_at_mut(MDNS_BROWSE_LABEL_SZ);
        let (host_buf, txt_buf) = rest.split_at_mut(MDNS_BROWSE_HOST_SZ);

        loop {
            let filter = responder.wait_browse_request().await;

            // Build the (sub)type browse name in OpenThread's DNS-SD domain.
            // `CommissionableFilter::service_type(.., false)` yields e.g.
            // `_matterc._udp` or `_L1234._sub._matterc._udp`; append the domain.
            let mut service_type = String::<64>::new();
            filter.service_type(&mut service_type, false);
            let mut service_name = String::<96>::new();
            let _ = write!(service_name, "{service_type}.default.service.arpa");

            let result = ot
                .dns_browse(service_name.as_str(), None, |response| {
                    let DnsResponse::Browse(response) = response else {
                        return;
                    };

                    let mut index = 0;
                    while let Ok(Some(label)) = response.service_instance(index, &mut *label_buf) {
                        index += 1;

                        let Ok(info) = response.service_info(label, &mut *host_buf, &mut *txt_buf)
                        else {
                            continue;
                        };

                        let Some(addr) = info.host_address else {
                            continue;
                        };

                        // The deposited instance name only needs a valid leading
                        // hex-id label + the commissionable service-type suffix in
                        // the `.local` form (the browse deposit matches on the id
                        // label and the TXT records, not the domain).
                        let mut instance_name = String::<96>::new();
                        let _ = write!(instance_name, "{label}._matterc._udp.local");

                        matter
                            .transport()
                            .try_deposit_mdns_browse(&MdnsRemoteService {
                                instance_name: DottedName(instance_name.as_str()),
                                port: Some(info.port),
                                addrs: core::iter::once(IpAddr::V6(addr)),
                                txt: MdnsTxt::new(info.txt_data.unwrap_or(&[])),
                                scope_id: 0,
                            });
                    }
                })
                .await;

            if let Err(e) = result {
                warn!("mDNS browse query failed: {:?}", e);
            }
        }
    }
}

impl Mdns for OtMdns<'_, '_> {
    async fn run<C, S>(
        &mut self,
        matter: &Matter<'_>,
        _crypto: &C,
        _net_stack: &S,
        _mac: &[u8],
        _ipv4: core::net::Ipv4Addr,
        _ipv6: &[core::net::Ipv6Addr],
        _interface: u32,
    ) -> Result<(), Error>
    where
        C: Crypto,
        S: NetStack,
    {
        OtMdns::run(self, matter).await.map_err(to_matter_err)
    }
}

/// The `KvBlobStore` key under which the persisted subset of the OpenThread settings is
/// stored, as one blob of `[key: u16 LE][len: u16 LE][value]` records.
pub const OT_SETTINGS_KEY: u16 = VENDOR_KEYS_START;

/// Forget the persisted OpenThread settings, as a factory reset does, except the SRP client's
/// key pair: the SRP server keeps the node's host name registered under that key, and refuses
/// another key for it until the registration expires.
///
/// Call it while OpenThread does not run.
pub fn reset_settings(kv: impl KvBlobStoreAccess) -> Result<(), Error> {
    kv.access(|kv, buf| {
        let Some(len) = kv.load(OT_SETTINGS_KEY, buf)?.map(|data| data.len()) else {
            return Ok(());
        };

        let mut offset = 0;
        let mut kept = None;

        while offset + 4 <= len {
            let key = u16::from_le_bytes([buf[offset], buf[offset + 1]]);
            let record = 4 + u16::from_le_bytes([buf[offset + 2], buf[offset + 3]]) as usize;

            if offset + record > len {
                break;
            }

            if key == SettingsKey::SrpEcdsaKey as u16 {
                kept = Some(offset..offset + record);
            }

            offset += record;
        }

        match kept {
            Some(record) => {
                let len = record.len();
                buf.copy_within(record, 0);

                let (data, buf) = buf.split_at_mut(len);

                kv.store(OT_SETTINGS_KEY, data, buf)?;
            }
            None => kv.remove(OT_SETTINGS_KEY, buf)?,
        }

        Ok(())
    })
}

/// The OpenThread settings that survive a reboot.
///
/// - `SrpEcdsaKey` _must_ be persisted, or else - upon device restart - the node fails to
///   re-register its SRP services (the SRP server sees a different key for the same host).
/// - `ActiveDataset`, `NetworkInfo` and `ParentInfo` let OpenThread restore its previous
///   attachment on start-up: with a still-valid child entry at the parent (child timeout not
///   yet elapsed) it re-attaches with a single `Child Update Request` exchange instead of a
///   full attach (discovery, `Parent Request`, `Child ID Request`). That is what makes a
///   deep-sleeping Sleepy End Device - one that reboots on every wake-up - viable. Restoring
///   the MAC/MLE frame counters from `NetworkInfo` also keeps the node's frames accepted by
///   its neighbors after the reboot.
/// - `KeySlaacIidSecretKey` keeps the node's SLAAC IPv6 addresses stable across reboots.
/// - `SrpClientInfo` remembers the SRP server the node registered with.
const PERSISTED_SETTINGS: &[SettingsKey] = &[
    SettingsKey::ActiveDataset,
    SettingsKey::NetworkInfo,
    SettingsKey::ParentInfo,
    SettingsKey::KeySlaacIidSecretKey,
    SettingsKey::SrpEcdsaKey,
    SettingsKey::SrpClientInfo,
];

/// Whether `key` is one of the persisted settings.
fn is_persisted_setting(key: u16) -> bool {
    PERSISTED_SETTINGS.iter().any(|k| *k as u16 == key)
}

/// A struct for implementing persistance of `openthread` settings - volatitle and
/// non-volatile (for selected keys)
pub struct OtPersist<'d, K> {
    settings: SharedRamSettings<'d, MatterRawMutex, fn(RamSettingsChange) -> bool>,
    kv: K,
}

impl<'d, K> OtPersist<'d, K>
where
    K: KvBlobStoreAccess,
{
    /// Create a new `OtPersist` instance
    ///
    /// # Arguments
    /// - `settings_buf`: A mutable reference to a buffer for storing `openthread` settings before they are persisted
    /// - `kv`: A key-value blob store access used for persisting a subset of the settings to non-volatile storage
    pub const fn new(settings_buf: &'d mut [u8], kv: K) -> Self {
        Self {
            settings: SharedRamSettings::new(RamSettings::new_with_signal_change(
                settings_buf,
                |change| match change {
                    RamSettingsChange::Added { key, .. }
                    | RamSettingsChange::Removed { key, .. } => is_persisted_setting(key),
                    RamSettingsChange::Clear => true,
                },
            )),
            kv,
        }
    }

    /// Return a reference to the `SharedRamSettings` instance to be used with `openthread`
    pub const fn settings(
        &self,
    ) -> &SharedRamSettings<'d, MatterRawMutex, fn(RamSettingsChange) -> bool> {
        &self.settings
    }

    /// Load the persisted subset of the settings (see `PERSISTED_SETTINGS`) from the
    /// `KvBlobStore` non-volatile storage
    pub fn load(&self) -> Result<(), Error> {
        self.kv.access(|kv, buf| {
            if let Some(data) = kv.load(OT_SETTINGS_KEY, buf)? {
                self.settings.with(|settings| {
                    let mut offset = 0;

                    while offset + 4 <= data.len() {
                        let key = u16::from_le_bytes([data[offset], data[offset + 1]]);
                        let len = u16::from_le_bytes([data[offset + 2], data[offset + 3]]) as usize;
                        offset += 4;

                        let Some(value) = data.get(offset..offset + len) else {
                            warn!("Truncated persisted OpenThread settings; ignoring the rest");
                            break;
                        };

                        unwrap!(settings.add(key, value));

                        offset += len;
                    }
                });
            }

            Ok(())
        })
    }

    /// Store the persisted subset of the settings (see `PERSISTED_SETTINGS`) to the
    /// `KvBlobStore` non-volatile storage
    pub fn store(&self) -> Result<(), Error> {
        self.kv.access(|kv, buf| {
            let offset = self.settings.with(|settings| {
                let mut offset = 0;

                for (key, value) in settings
                    .iter()
                    .filter(|(key, _)| is_persisted_setting(*key))
                {
                    assert!(value.len() + 4 <= buf.len() - offset);

                    buf[offset..offset + 2].copy_from_slice(&key.to_le_bytes());
                    buf[offset + 2..offset + 4]
                        .copy_from_slice(&(value.len() as u16).to_le_bytes());
                    offset += 4;

                    buf[offset..offset + value.len()].copy_from_slice(value);
                    offset += value.len();
                }

                offset
            });

            let (data, buf) = buf.split_at_mut(offset);

            Ok(kv.store(OT_SETTINGS_KEY, data, buf)?)
        })
    }

    /// Run the `OtPersist` instance by waiting for changes in the settings and persisting them
    /// to non-volatile storage
    pub async fn run(&self) -> Result<(), Error> {
        let wait_changed = || poll_fn(|cx| self.settings.poll_changed(cx));

        loop {
            wait_changed().await;

            self.store()?;
        }
    }
}

pub(crate) fn to_net_matter_err(err: OtError) -> NetCtlError {
    NetCtlError::Other(to_matter_err(err))
}

pub(crate) fn to_matter_err(err: OtError) -> Error {
    error!("OpenThread error: {:?}", err);

    ErrorCode::NoNetworkInterface.into()
}

pub(crate) fn radio_to_matter_err<E: core::fmt::Debug>(err: E) -> Error {
    error!("Radio error: {:?}", debug2format!(err));

    ErrorCode::NoNetworkInterface.into()
}
