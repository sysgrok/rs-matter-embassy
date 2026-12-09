//! BLE: `NimbleBtpGattPeripheral` - an implementation of the `GattPeripheral` trait from
//! `rs-matter`, on top of the NimBLE C host, as exposed by the `nimble-rs` crate.
//!
//! An alternative to the `trouble-host` backend in the sibling `trouble` module. Both drive a
//! plain `bt-hci` controller, so the choice is purely which host stack ends up in the binary.

use core::cell::Cell;
use core::pin::pin;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

use nimble_rs::gap::{conn_find, BleAdvParams, GapEvent};
use nimble_rs::gatt::att_mtu;
use nimble_rs::gatt::server::{BleGattRegister, GattServices, GattsEvent};
use nimble_rs::{gatt_services, Ble, BleError, BleUuid, HostEvent};

use rs_matter::crypto::Rng;
use rs_matter::error::{Error, ErrorCode};
use rs_matter::stack::ble::GattPeripheral;
use rs_matter::transport::network::btp::{
    AdvData, Btp, C1_CHARACTERISTIC_UUID, C2_CHARACTERISTIC_UUID, C3_CHARACTERISTIC_UUID,
    MATTER_BLE_SERVICE_UUID16,
};
use rs_matter::transport::network::BtAddr;
use rs_matter::utils::cell::RefCell;
use rs_matter::utils::futures::{select, Coalesce};
use rs_matter::utils::init::{init, Init};
use rs_matter::utils::storage::Vec;
use rs_matter::utils::sync::blocking::Mutex;
use rs_matter::utils::sync::Signal;

use super::ControllerRef;

/// A GATT central (Matter Commissioner-side) BTP transport. Not part of any `MatterStack`
/// assembly - a standalone utility for `rs-matter` users taking the Controller role.
#[cfg(feature = "nimble-central")]
mod central;
#[cfg(feature = "nimble-central")]
pub use central::{NimbleBtpGattClient, NimbleBtpGattClientContext};

/// The `bt-hci` controller contract of the selected BLE backend.
pub use nimble_rs::Controller;

/// The BTP GATT context of the selected BLE backend.
pub type BtpGattContext = NimbleBtpGattContext;

/// The BTP GATT peripheral of the selected BLE backend.
pub type BtpGattPeripheral<'a, R, C> = NimbleBtpGattPeripheral<'a, R, C>;

/// A size which is enough to accommodate the maximum BTP payload plus the GATT header.
/// NimBLE's preferred ATT MTU is 256, so a C1 write can be up to 253 bytes.
const MAX_MTU_SIZE: usize = 512;

/// The maximum size of the BTP advertising payload (AD1 Flags + AD2 UUID16 & Service Data).
const MAX_ADV_DATA_SIZE: usize = 32;

// Raw NimBLE constants. `nimble-rs` does not re-export its `-sys` crate, so the handful of values
// the BTP peripheral needs are spelled out here.
/// `BLE_GAP_CONN_MODE_UND` - connectable, undirected advertising.
const BLE_GAP_CONN_MODE_UND: u8 = 2;
/// `BLE_GAP_DISC_MODE_GEN` - general discoverable mode.
const BLE_GAP_DISC_MODE_GEN: u8 = 2;
/// `BLE_ATT_ERR_INSUFFICIENT_RES` - the ATT error returned when a write cannot be buffered.
const BLE_ATT_ERR_INSUFFICIENT_RES: u8 = 0x11;
/// `BLE_HS_EDONE` - the status a completed (peer-confirmed) indication reports.
const BLE_HS_EDONE: i32 = 14;
/// `BLE_ERR_REM_USER_CONN_TERM` - the HCI reason "remote user terminated connection".
const BLE_ERR_REM_USER_CONN_TERM: u8 = 0x13;

extern "C" {
    /// NimBLE's `ble_gap_terminate`, which `nimble-rs` wraps only with its `central` feature.
    fn ble_gap_terminate(conn_handle: u16, hci_reason: u8) -> core::ffi::c_int;
    /// NimBLE's `ble_gap_adv_active`, which `nimble-rs` does not wrap.
    fn ble_gap_adv_active() -> core::ffi::c_int;
}

/// The advertising interval, in NimBLE's 0.625ms units (160ms).
///
/// Set explicitly rather than left at 0: NimBLE reads 0 as "use the defaults", which for
/// connectable undirected advertising is `BLE_GAP_ADV_FAST_INTERVAL1` - 30-60ms, indefinitely.
/// That is 3-5x more radio airtime than the `trouble` backend asks for (its
/// `AdvertisementParameters::default()` is a flat 160ms), and on parts where BLE and 802.15.4
/// share one radio behind MPSL, every advertising event is a timeslot taken away from Thread.
/// Matching `trouble` keeps the two backends comparable and Thread coexistence unpenalized.
const ADV_ITVL: u16 = (160_000u32 / 625) as u16;

// The Matter BTP service UUIDs, as `const BleUuid`s (NimBLE stores 128-bit UUIDs LSB-first; the
// `BleUuid` constructors handle that).
/// The UUID of the Matter BTP GATT service.
pub const BTP_SERVICE_UUID: BleUuid = BleUuid::uuid16(MATTER_BLE_SERVICE_UUID16);
/// The UUID of characteristic `C1` of the Matter BTP GATT service, which the peer writes.
pub const BTP_C1_UUID: BleUuid = BleUuid::uuid128(C1_CHARACTERISTIC_UUID);
/// The UUID of characteristic `C2` of the Matter BTP GATT service, which is indicated to the peer.
pub const BTP_C2_UUID: BleUuid = BleUuid::uuid128(C2_CHARACTERISTIC_UUID);
/// The UUID of characteristic `C3` of the Matter BTP GATT service, which the peer reads.
pub const BTP_C3_UUID: BleUuid = BleUuid::uuid128(C3_CHARACTERISTIC_UUID);

// The Matter BTP GATT service, defined statically at compile time (in flash). `C1` is written by
// the peer, `C2` is indicated to the peer, `C3` is read by the peer.
gatt_services!(SERVICES {
    primary(BTP_SERVICE_UUID) {
        chr(BTP_C1_UUID, Write);
        chr(BTP_C2_UUID, Indicate);
        chr(BTP_C3_UUID, Read);
    }
});

/// The GATT service table type, as the `S` type parameter of the `Ble` host it is registered with.
/// The `2` is the one Matter BTP service plus the table's null terminator - if `SERVICES` above
/// ever grows another service, this alias no longer matches and the compiler says so.
type Services = &'static GattServices<2>;

/// The GATT service table with just the Matter BTP service, for a `Ble` host built by the user
/// (see `NimbleBtpGattService`).
pub static BTP_SERVICES: &GattServices<2> = &SERVICES;

/// The attribute handles of the Matter BTP characteristics, `0` until the `Ble` host reports them.
#[derive(Clone, Copy)]
struct BtpHandles {
    c1: u16,
    c2: u16,
    c3: u16,
}

impl BtpHandles {
    const fn new() -> Self {
        Self {
            c1: 0,
            c2: 0,
            c3: 0,
        }
    }
}

/// The state of the connection to the (single) peer we are talking to.
#[derive(Debug, Clone)]
struct Connection {
    peer: BtAddr,
    conn_handle: u16,
    subscribed: bool,
    mtu: Option<u16>,
}

struct State {
    connection: Option<Connection>,
    conn_gen: usize,
    /// The `conn_gen` the BTP session was last reset for (see `State::sync_btp`)
    btp_gen: Option<usize>,
    in_data: Vec<u8, MAX_MTU_SIZE>,
    out_data: Vec<u8, MAX_MTU_SIZE>,
    /// Set by the host-sync / disconnect hooks to request (re)advertising; consumed by the outgoing
    /// pump (advertising is synchronous, so it needs no future of its own).
    need_advertise: bool,
    /// Whether advertising was started and no connection came from it yet
    advertising: bool,
    /// The raw advertising payload, kept so that advertising can be restarted on disconnect
    adv_data: Vec<u8, MAX_ADV_DATA_SIZE>,
}

impl State {
    #[inline(always)]
    const fn new() -> Self {
        Self {
            connection: None,
            conn_gen: 0,
            btp_gen: None,
            in_data: Vec::new(),
            out_data: Vec::new(),
            need_advertise: false,
            advertising: false,
            adv_data: Vec::new(),
        }
    }

    fn init() -> impl Init<Self> {
        init!(Self {
            connection: None,
            conn_gen: 0,
            btp_gen: None,
            in_data <- Vec::init(),
            out_data <- Vec::init(),
            need_advertise: false,
            advertising: false,
            adv_data <- Vec::init(),
        })
    }

    /// Reset the BTP session if it still belongs to a previous BLE connection.
    ///
    /// Every BLE connection is a brand-new BTP session. Both pumps - the incoming one and the
    /// outgoing one - call this under the state lock before they touch `btp`, so that neither
    /// can ever operate on the session of a connection that is already gone. In particular the
    /// outgoing pump must not push a frame left over from the previous session (typically a
    /// stand-alone ACK that became due after the peer had disconnected) down the new connection:
    /// that frame carries the old session's sequence numbers and precedes the handshake response.
    fn sync_btp(&mut self, btp: &Btp) {
        if self.btp_gen != Some(self.conn_gen) {
            btp.reset();
            self.btp_gen = Some(self.conn_gen);
        }
    }
}

/// The `'static` state of the `NimbleBtpGattPeripheral` and `NimbleBtpGattService` structs, and
/// the event hooks of the `Ble` host which feed it.
/// Isolated as a separate struct to allow for `const fn` construction
/// and static allocation.
pub struct NimbleBtpGattContext {
    state: Mutex<RefCell<State>, CriticalSectionRawMutex>,
    /// Whether the current outgoing indication is still awaiting the peer's acknowledgment. Kept
    /// *outside* `state` (and its `RefCell`) on purpose: NimBLE can deliver `NotifyComplete`
    /// synchronously from within `ble.indicate()`, which runs while `process_outgoing` holds
    /// `state.borrow_mut()`. A separate (nestable) critical-section cell lets that re-entrant hook
    /// clear it without re-borrowing `state` (which would panic with `BorrowMutError`).
    out_nack: Mutex<Cell<bool>, CriticalSectionRawMutex>,
    /// The attribute handles of the BTP characteristics, from the registration events. Outside of
    /// `state` for the same reason as `out_nack`.
    handles: Mutex<Cell<BtpHandles>, CriticalSectionRawMutex>,
    /// A signal used to awake the `process_incoming()` loop as there might be incoming data (c1 writes) to process.
    notify_process_incoming: Signal<Option<()>, CriticalSectionRawMutex>,
    /// A signal used to awake the `process_outgoing()` loop as there might be outgoing data (c2
    /// indications) to process, or (re)advertising to (re)start.
    notify_process_outgoing: Signal<Option<()>, CriticalSectionRawMutex>,
}

impl NimbleBtpGattContext {
    /// Create a new instance.
    #[allow(clippy::large_stack_frames)]
    #[inline(always)]
    pub const fn new() -> Self {
        Self {
            state: Mutex::new(RefCell::new(State::new())),
            out_nack: Mutex::new(Cell::new(false)),
            handles: Mutex::new(Cell::new(BtpHandles::new())),
            notify_process_incoming: Signal::new(None),
            notify_process_outgoing: Signal::new(None),
        }
    }

    /// Return an in-place initializer for `NimbleBtpGattContext`.
    #[allow(clippy::large_stack_frames)]
    pub fn init() -> impl Init<Self> {
        init!(Self {
            state <- Mutex::init(RefCell::init(State::init())),
            out_nack: Mutex::new(Cell::new(false)),
            handles: Mutex::new(Cell::new(BtpHandles::new())),
            notify_process_incoming <- Signal::init(None),
            notify_process_outgoing <- Signal::init(None),
        })
    }

    /// Pass a host event of the `Ble` host to the service, which the user handles too.
    ///
    /// The service advertises once the host is in sync, and again after every reset of the host.
    pub fn on_host_event(&self, event: HostEvent) {
        if matches!(event, HostEvent::Sync) {
            self.state.lock(|state| {
                let mut state = state.borrow_mut();

                // A host reset ends the advertising
                state.advertising = false;
                state.need_advertise = true;
            });

            self.notify_process_outgoing.signal(());
        }
    }

    /// Pass a GAP event of the `Ble` host to the service: `Ok` with what the hook returns if the
    /// event is one of the service, else `Err` with the event, for the user to handle.
    ///
    /// The subscription and indication events of the BTP service come to the GATT server hook.
    pub fn on_gap_event<'e>(&self, event: GapEvent<'e>) -> Result<i32, GapEvent<'e>> {
        if !self.owns_gap_event(&event) {
            return Err(event);
        }

        match event {
            GapEvent::Connect {
                conn_handle,
                status,
            } => {
                // The advertising has ended
                self.state.lock(|s| s.borrow_mut().advertising = false);

                if status.is_err() {
                    warn!("BLE connection failed: {:?}", debug2format!(status));
                    // The attempt failed, so we have to advertise again.
                    self.state.lock(|s| s.borrow_mut().need_advertise = true);
                    self.notify_process_outgoing.signal(());
                    return Ok(0);
                }

                let peer = conn_find(conn_handle)
                    .map(|desc| BtAddr(desc.peer_addr().val()))
                    .unwrap_or(BtAddr([0; 6]));
                let mtu = att_mtu(conn_handle).ok();

                self.state.lock(|state| {
                    let mut state = state.borrow_mut();

                    state.conn_gen = state.conn_gen.wrapping_add(1);
                    state.in_data.clear();
                    state.out_data.clear();
                    state.connection = Some(Connection {
                        peer,
                        conn_handle,
                        subscribed: false,
                        mtu,
                    });
                });

                self.set_out_nack(false);

                info!("BLE connected, handle: {}", conn_handle);

                self.notify_process_incoming.signal(());
            }
            GapEvent::Disconnect { reason, .. } => {
                self.state.lock(|state| {
                    let mut state = state.borrow_mut();

                    state.connection = None;
                    state.in_data.clear();
                    state.out_data.clear();
                    // Nobody is connected anymore, so become discoverable again.
                    state.need_advertise = true;
                });

                self.set_out_nack(false);

                info!("BLE disconnected, reason: {:?}", debug2format!(reason));

                self.notify_process_incoming.signal(());
                self.notify_process_outgoing.signal(());
            }
            GapEvent::Mtu { value, .. } => {
                self.state.lock(|state| {
                    if let Some(conn) = state.borrow_mut().connection.as_mut() {
                        conn.mtu = Some(value);
                    }
                });

                trace!("MTU negotiated: {}", value);
            }
            _ => {}
        }

        Ok(0)
    }

    /// Pass a GATT server event of the `Ble` host to the service: `Ok` with what the hook returns if
    /// the event is one of the service, else `Err` with the event, for the user to handle.
    ///
    /// Learn the BTP handles, ingest `C1` writes, answer `C3` reads (empty), and track `C2`
    /// subscriptions and indication completions.
    pub fn on_gatts_event<'e>(&self, event: GattsEvent<'e>) -> Result<u8, GattsEvent<'e>> {
        let handles = self.handles();

        let ours = match &event {
            // Taken even when no service runs, as the host registers the services when it starts
            GattsEvent::Register(BleGattRegister::Characteristic {
                uuid, val_handle, ..
            }) => self.set_handle(uuid, *val_handle),
            GattsEvent::Register(_) => false,
            GattsEvent::Write { attr_handle, .. } => *attr_handle == handles.c1,
            GattsEvent::Read { attr_handle, .. } => *attr_handle == handles.c3,
            GattsEvent::SubscriptionChanged { attr_handle, .. }
            | GattsEvent::NotifyComplete { attr_handle, .. } => *attr_handle == handles.c2,
        };

        if !ours {
            return Err(event);
        }

        match event {
            GattsEvent::Register(_) => {}
            // A `C1` write carries an incoming BTP packet.
            GattsEvent::Write {
                conn_handle, data, ..
            } => {
                let result = self.state.lock(|state| {
                    let mut state = state.borrow_mut();

                    match state.connection.as_ref() {
                        Some(conn) if conn.conn_handle == conn_handle => (),
                        // Not from the peer of the service
                        _ => return Ok(false),
                    }

                    if !state.in_data.is_empty() {
                        // The previous write has not been processed yet.
                        return Err(());
                    }

                    state.in_data.resize_default(MAX_MTU_SIZE).map_err(|_| ())?;

                    let len = data.read(&mut state.in_data).map_err(|_| ())?;
                    state.in_data.truncate(len);

                    Ok(true)
                });

                match result {
                    Ok(true) => self.notify_process_incoming.signal(()),
                    Ok(false) => (),
                    Err(()) => return Ok(BLE_ATT_ERR_INSUFFICIENT_RES),
                }
            }
            // A `C3` read: answered with an empty payload (no additional commissioning data).
            GattsEvent::Read { .. } => {}
            // A `C2` subscription change: gate outgoing indications on it. Teardown and bond
            // restore report the resulting state too, so `cur_indicate` is all we need.
            GattsEvent::SubscriptionChanged {
                conn_handle,
                cur_indicate,
                ..
            } => {
                self.state.lock(|state| {
                    if let Some(conn) = state.borrow_mut().connection.as_mut() {
                        if conn.conn_handle == conn_handle {
                            conn.subscribed = cur_indicate;
                        }
                    }
                });

                info!(
                    "Peer {} to `C2`",
                    if cur_indicate {
                        "subscribed"
                    } else {
                        "unsubscribed"
                    }
                );

                self.notify_process_outgoing.signal(());
            }
            // An indication completed (peer confirmed, or it failed); the next one may go out.
            GattsEvent::NotifyComplete {
                indication, status, ..
            } => {
                if indication && (status == BLE_HS_EDONE || status != 0) {
                    // `out_nack` lives *outside* `state`, so this can run re-entrantly from inside
                    // `ble.indicate()` (which is called while `process_outgoing` holds
                    // `state.borrow_mut()`) without re-borrowing `state`.
                    self.set_out_nack(false);

                    self.notify_process_outgoing.signal(());
                }
            }
        }

        Ok(0)
    }

    pub(crate) fn reset(&self) {
        self.state.lock(|state| {
            let mut state = state.borrow_mut();

            state.connection = None;
            state.btp_gen = None;
            state.in_data.clear();
            state.out_data.clear();
            state.adv_data.clear();
            state.need_advertise = false;
            state.advertising = false;
        });

        self.set_out_nack(false);

        self.notify_process_incoming.modify(|state| {
            *state = None;
            (false, ())
        });

        self.notify_process_outgoing.modify(|state| {
            *state = None;
            (false, ())
        });
    }

    /// The handle of the connection to the peer, if there is one.
    pub(crate) fn conn_handle(&self) -> Option<u16> {
        self.state.lock(|state| {
            state
                .borrow()
                .connection
                .as_ref()
                .map(|conn| conn.conn_handle)
        })
    }

    /// Whether a GAP event of the `Ble` host is one of the BTP connection.
    fn owns_gap_event(&self, event: &GapEvent<'_>) -> bool {
        self.state.lock(|state| {
            let state = state.borrow();

            match event {
                // NimBLE ends the advertising before it reports the connection which came from it
                GapEvent::Connect { .. } => {
                    // SAFETY: a plain NimBLE host call, like the ones `nimble-rs` wraps
                    state.advertising && unsafe { ble_gap_adv_active() } == 0
                }
                GapEvent::Disconnect { conn_handle, .. } | GapEvent::Mtu { conn_handle, .. } => {
                    state
                        .connection
                        .as_ref()
                        .is_some_and(|conn| conn.conn_handle == *conn_handle)
                }
                _ => false,
            }
        })
    }

    /// The attribute handles of the BTP characteristics.
    fn handles(&self) -> BtpHandles {
        self.handles.lock(Cell::get)
    }

    /// Record the value handle of the BTP characteristic `uuid`; `false` if it is none of them.
    fn set_handle(&self, uuid: &BleUuid, val_handle: u16) -> bool {
        self.handles.lock(|cell| {
            let mut handles = cell.get();

            let handle = if *uuid == BTP_C1_UUID {
                &mut handles.c1
            } else if *uuid == BTP_C2_UUID {
                &mut handles.c2
            } else if *uuid == BTP_C3_UUID {
                &mut handles.c3
            } else {
                return false;
            };

            *handle = val_handle;
            cell.set(handles);

            true
        })
    }

    fn out_nack(&self) -> bool {
        self.out_nack.lock(|out_nack| out_nack.get())
    }

    fn set_out_nack(&self, value: bool) {
        self.out_nack.lock(|out_nack| out_nack.set(value));
    }
}

impl Default for NimbleBtpGattContext {
    // TODO
    #[allow(clippy::large_stack_frames)]
    fn default() -> Self {
        Self::new()
    }
}

/// A GATT peripheral implementation for the BTP protocol in `rs-matter` via `nimble-rs`.
/// Implements the `GattPeripheral` trait.
pub struct NimbleBtpGattPeripheral<'a, R, C> {
    // TODO: Ideally this should be the controller itself, but this is not possible
    // until `bt-hci` is updated with `impl<C: Controller>` Controller for &C {}`
    ble_ctl: C,
    /// Unused: NimBLE derives its own identity address (the controller's public one, or a random
    /// static one it generates and keeps). Present only so that the two backends share a
    /// constructor signature.
    _rand: Option<R>,
    context: &'a NimbleBtpGattContext,
}

impl<'a, R, C> NimbleBtpGattPeripheral<'a, R, C>
where
    R: Rng + Copy,
    C: Controller,
{
    /// Create a new instance.
    pub const fn new(ble_ctl: C, rand: Option<R>, context: &'a NimbleBtpGattContext) -> Self {
        Self {
            ble_ctl,
            _rand: rand,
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

        // Declared before the host, as it borrows them
        let on_host = move |event| context.on_host_event(event);
        let on_gap = move |event: GapEvent<'_>| context.on_gap_event(event).unwrap_or(0);
        let on_gatts = move |event: GattsEvent<'_>| context.on_gatts_event(event).unwrap_or(0);

        // Initialize the host and register the static Matter BTP service table (in flash). The host
        // is not driven yet - that happens in `Ble::run` below, after the hooks are set.
        //
        // TODO: inject an MPSL-aware `Parker` here (`Ble::new_with_services_and_parker`) for the
        // `nrf` backend.
        //
        // A NimBLE host call that sends an HCI command blocks until the controller acks it, and
        // `nimble-rs` spends that wait in `hci::pump_manual` + `Parker::park` - which on bare-metal
        // ARM defaults to a bare `WFE`. Nothing else on the executor is polled meanwhile, and on
        // Nordic silicon that includes `mpsl.run()`, whose low-priority processing the 802.15.4
        // timeslots depend on (see `wireless::thread::nrf`): starve it and a scheduled TX never
        // completes and RX never re-arms. `trouble` is fully async and never withholds the
        // executor this way.
        //
        // The fix is a `Parker` that services MPSL's low-priority work before sleeping - either by
        // polling a pinned `mpsl.run()` (the trick `nimble-rs` itself uses to keep its HCI pump
        // alive across such waits) or by calling `mpsl_low_priority_process()` directly. It needs a
        // parker threaded through `NimbleBtpGattPeripheral` from the nRF driver that owns the MPSL
        // instance, so it is not a local change.
        //
        // Only worth doing if Thread coexistence misbehaves: the stalls are short (one HCI
        // command-ack round-trip to an in-process controller), and Thread has been stable since the
        // advertising interval stopped competing with it for radio timeslots (see `ADV_ITVL`).
        let ble: Ble<'_, Services> = Ble::new_with_services(BTP_SERVICES).map_err(|e| {
            error!(
                "NimBLE host init failed: {:?}. `BleError(6)` (`BLE_HS_ENOMEM`) means the C heap \
                 is too small - the host allocates its mbuf / transport pools (~13K with the \
                 stock counts) and its GATT registry from it",
                debug2format!(e)
            );
            Error::from(ErrorCode::BtpError)
        })?;

        ble.host_subscribe(&on_host);
        ble.gap_subscribe(&on_gap);
        ble.gatts_subscribe(&on_gatts);

        // Dropped after the service, as its HCI pump carries the commands the service sends when
        // dropped
        let mut host = pin!(Self::run_host(&ble, &self.ble_ctl));

        let mut service = NimbleBtpGattService::new(&ble, context);
        let mut service_task = pin!(service.run(btp, service_name, service_adv_data));

        select(&mut service_task, &mut host).coalesce().await
    }

    /// Drive the NimBLE host over the BLE controller. Only ever returns an error.
    async fn run_host(ble: &Ble<'_, Services>, ble_ctl: &C) -> Result<(), Error> {
        let err = ble
            .run(ControllerRef::new(ble_ctl))
            .await
            .expect_err("The NimBLE host cannot complete successfully");

        Err(to_matter_err_ble(err))
    }
}

impl<R, C> GattPeripheral for NimbleBtpGattPeripheral<'_, R, C>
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
        NimbleBtpGattPeripheral::run(self, btp, service_name, adv_data)
            .await
            .map_err(|_| {
                error!("Running NimbleBtpGattPeripheral failed");
                ErrorCode::BtpError
            })?;

        Ok(())
    }
}

/// A GATT peripheral implementation for the BTP protocol in `rs-matter`, over a `nimble-rs` `Ble`
/// host which the user builds and runs, e.g. to use the central role of the same BLE controller
/// too. Implements the `GattPeripheral` trait.
///
/// The user sets up the host for it:
/// - The host has a static GATT service table with the Matter BTP service: `BTP_SERVICES`, or a
///   `gatt_services!` table of the user with a primary `BTP_SERVICE_UUID` service of
///   `BTP_C1_UUID` (`Write`), `BTP_C2_UUID` (`Indicate`) and `BTP_C3_UUID` (`Read`).
/// - The host, GAP and GATT server hooks are subscribed before `Ble::run`, and they pass every
///   event to `on_host_event`, `on_gap_event` and `on_gatts_event` of the context of the service
///   first. They handle only the events which those give back.
/// - The host has room for one connection more than the user's own ones (the `max-connections-*`
///   features of `nimble-rs`).
/// - The user does not advertise, as the service does.
///
/// The Matter stack gets it in a `PreexistingGatt`.
///
/// ```ignore
/// gatt_services!(SERVICES {
///     primary(BTP_SERVICE_UUID) {
///         chr(BTP_C1_UUID, Write);
///         chr(BTP_C2_UUID, Indicate);
///         chr(BTP_C3_UUID, Read);
///     }
///     primary(MY_SERVICE_UUID) { /* own characteristics */ }
/// });
///
/// let context: &'static NimbleBtpGattContext = ...;
///
/// // Declared before the host, as it borrows them
/// let on_host = move |e| {
///     context.on_host_event(e);
///     my_host(e)
/// };
/// let on_gap = move |e: GapEvent<'_>| match context.on_gap_event(e) {
///     Ok(rc) => rc,
///     Err(e) => my_gap(e),
/// };
/// let on_gatts = move |e: GattsEvent<'_>| match context.on_gatts_event(e) {
///     Ok(rc) => rc,
///     Err(e) => my_gatts(e),
/// };
///
/// let ble = Ble::new_with_services(&SERVICES)?;
/// ble.host_subscribe(&on_host);
/// ble.gap_subscribe(&on_gap);
/// ble.gatts_subscribe(&on_gatts);
///
/// let service = NimbleBtpGattService::new(&ble, context);
/// // `ble.run(controller)` runs next to the Matter stack, which runs `service` as its
/// // `GattPeripheral`
/// ```
pub struct NimbleBtpGattService<'a, const N: usize> {
    ble: &'a Ble<'a, &'static GattServices<N>>,
    context: &'a NimbleBtpGattContext,
}

impl<'a, const N: usize> NimbleBtpGattService<'a, N> {
    /// Create a new instance.
    pub const fn new(
        ble: &'a Ble<'a, &'static GattServices<N>>,
        context: &'a NimbleBtpGattContext,
    ) -> Self {
        Self { ble, context }
    }

    /// Run the GATT service: advertise, serve the peer which connects, and advertise again once
    /// it is gone.
    pub async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        service_adv_data: &AdvData,
    ) -> Result<(), Error> {
        let context = self.context;

        context.reset();

        context.state.lock(|state| {
            let mut state = state.borrow_mut();

            for byte in service_adv_data.iter() {
                state
                    .adv_data
                    .push(byte)
                    .map_err(|_| Error::new(ErrorCode::NoSpace))?;
            }

            Ok::<_, Error>(())
        })?;

        self.ble
            .set_device_name(service_name)
            .map_err(to_matter_err_ble)?;

        info!("BTP service started, device name set to `{}`", service_name);

        // A host which is in sync already reports no `Sync` event
        if self.ble.synced() {
            context.state.lock(|s| s.borrow_mut().need_advertise = true);
        }

        // Dropped first, while the host runs still: its HCI pump carries the commands this sends
        let _stop = StopOnDrop {
            ble: self.ble,
            context,
        };

        // Two concurrent pumps: incoming C1 writes, and outgoing C2 indications - the latter of
        // which also drives (re)advertising synchronously, so that needs no future of its own.
        // This keeps the `run` future (which rs-matter-stack bump-allocates) small.
        select(self.process_incoming(btp), self.process_outgoing(btp))
            .coalesce()
            .await
    }

    /// Process incoming writes on characteristic `C1` from a remote peer.
    ///
    /// While it might seem that this can be done directly from the GATTS hook, this is not
    /// generally possible because `Btp` might not be `Sync`, while the hook has to be.
    async fn process_incoming(&self, btp: &Btp) -> Result<(), Error> {
        loop {
            let processed = self.context.state.lock(|state| {
                let mut state = state.borrow_mut();

                // Copy the connection out so the `in_data` borrows below are unambiguous.
                let conn = state.connection.as_ref().map(|c| (c.mtu, c.peer));

                if let Some((mtu, peer)) = conn {
                    state.sync_btp(btp);

                    if !state.in_data.is_empty() {
                        btp.process_incoming(mtu, peer, &state.in_data)?;

                        // Unlike e.g. Bluedroid, NimBLE has already acknowledged the write.
                        state.in_data.clear();

                        return Ok::<_, Error>(true);
                    }
                }

                Ok(false)
            })?;

            if !processed {
                self.context.notify_process_incoming.wait_signalled().await;
            }
        }
    }

    /// Indicate new data on characteristic `C2` to a remote peer, and drive (re)advertising.
    async fn process_outgoing(&self, btp: &Btp) -> Result<(), Error> {
        loop {
            // (Re)advertise if the host-sync / disconnect hooks requested it. Synchronous, so it
            // adds no state to this future.
            if self
                .context
                .state
                .lock(|s| core::mem::take(&mut s.borrow_mut().need_advertise))
            {
                if let Err(e) = self.advertise() {
                    error!("Cannot start advertising: {:?}", debug2format!(e));
                }
            }

            let processed = self.context.state.lock(|state| {
                let mut state = state.borrow_mut();
                let state = &mut *state;

                let (mtu, conn_handle) = match state.connection.as_ref() {
                    // Peer is connected and subscribed to indications.
                    Some(conn) if conn.subscribed => (conn.mtu, conn.conn_handle),
                    _ => return Ok::<_, Error>(false),
                };

                // Never emit anything on behalf of a previous connection's session.
                state.sync_btp(btp);

                if self.context.out_nack() {
                    // The previous indication has not been acknowledged by the peer yet.
                    return Ok(false);
                }

                let c2_handle = self.context.handles().c2;
                if c2_handle == 0 {
                    return Ok(false);
                }

                unwrap!(state.out_data.resize_default(MAX_MTU_SIZE));

                let len = btp.process_outgoing(mtu, &mut state.out_data)?;
                if len == 0 {
                    return Ok(false);
                }

                // Mark unacked *before* the send: NimBLE may deliver `NotifyComplete` synchronously
                // from within `indicate`, and that hook clears `out_nack` - which must win, so it has
                // to be set first. Because `out_nack` lives outside `state`, that re-entrant hook
                // does not touch the `state` borrow we are still holding here, so `indicate` can be
                // called in place - no copy of `out_data` out of the borrow, no bigger future.
                self.context.set_out_nack(true);

                match self
                    .ble
                    .indicate(conn_handle, c2_handle, &state.out_data[..len])
                {
                    Ok(()) => {
                        trace!("Indicated {} bytes", len);
                        Ok(true)
                    }
                    Err(e) => {
                        // The send failed: clear the flag so a later attempt is not blocked forever
                        // by a phantom in-flight indication.
                        self.context.set_out_nack(false);
                        Err(to_matter_err_ble(e))
                    }
                }
            })?;

            if !processed {
                select(
                    btp.wait_outgoing(),
                    self.context.notify_process_outgoing.wait_signalled(),
                )
                .coalesce()
                .await;
            }
        }
    }

    /// Configure and (re)start connectable, undirected advertising. Synchronous - deliberately not a
    /// separate async task, so the bump-allocated `run` future stays small.
    fn advertise(&self) -> Result<(), Error> {
        let ble = self.ble;

        // Infers (and, if need be, generates) the identity address to advertise with: the
        // controller's public address where it has one, a random static one otherwise.
        let (_, own_addr_type) = ble.address().map_err(to_matter_err_ble)?;

        let adv_data = self
            .context
            .state
            .lock(|state| state.borrow().adv_data.clone());

        ble.adv_set_data(&adv_data).map_err(to_matter_err_ble)?;

        let params = BleAdvParams {
            conn_mode: BLE_GAP_CONN_MODE_UND,
            disc_mode: BLE_GAP_DISC_MODE_GEN,
            itvl_min: ADV_ITVL,
            itvl_max: ADV_ITVL,
            ..Default::default()
        };

        ble.adv_start(own_addr_type, &params)
            .map_err(to_matter_err_ble)?;

        self.context
            .state
            .lock(|s| s.borrow_mut().advertising = true);

        info!("Advertising started");

        Ok(())
    }
}

impl<const N: usize> GattPeripheral for NimbleBtpGattService<'_, N> {
    async fn run(
        &mut self,
        btp: &Btp,
        service_name: &str,
        adv_data: &AdvData,
    ) -> Result<(), Error> {
        NimbleBtpGattService::run(self, btp, service_name, adv_data)
            .await
            .map_err(|_| {
                error!("Running NimbleBtpGattService failed");
                ErrorCode::BtpError
            })?;

        Ok(())
    }
}

/// Stops advertising and drops the peer when `run` returns or its future is dropped. The
/// `rs-matter` stack stops BLE that way when a commissioning window closes.
///
/// Dropping the `Ble` host tells the controller nothing, so a controller that outlives `run` (see
/// `ControllerGattPeripheral`) would go on advertising, or keep the link, with no host behind it.
struct StopOnDrop<'r, S> {
    ble: &'r Ble<'r, S>,
    context: &'r NimbleBtpGattContext,
}

impl<S> Drop for StopOnDrop<'_, S> {
    fn drop(&mut self) {
        // Fails with `BLE_HS_EALREADY` when not advertising
        if self.ble.adv_stop().is_ok() {
            info!("Advertising stopped");
        }

        // So that a connection of the user is not taken for one of the service
        self.context
            .state
            .lock(|s| s.borrow_mut().advertising = false);

        if let Some(conn_handle) = self.context.conn_handle() {
            // SAFETY: a plain NimBLE host call, like the ones `nimble-rs` wraps
            unsafe {
                ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
        }
    }
}

fn to_matter_err_ble(e: BleError) -> Error {
    error!("BLE error: {:?}", debug2format!(e));
    ErrorCode::BtpError.into()
}
