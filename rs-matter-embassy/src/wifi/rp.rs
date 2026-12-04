use core::cell::Cell;

use cyw43::{Control, JoinAuth, JoinError, JoinOptions, ScanOptions};

use crate::fmt::Bytes;

use crate::matter::dm::clusters::net_comm::{
    NetCtl, NetCtlError, NetworkScanInfo, NetworkType, WiFiBandEnum, WiFiSecurityBitmap,
    WirelessCreds,
};
use crate::matter::dm::clusters::wifi_diag::{
    SecurityTypeEnum, WiFiVersionEnum, WifiDiag, WirelessDiag,
};
use crate::matter::dm::networks::NetChangeNotif;
use crate::matter::error::{Error, ErrorCode};
use crate::matter::tlv::Nullable;
use crate::matter::utils::sync::blocking::Mutex;
use crate::matter::utils::sync::IfMutex;
use crate::matter::utils::timers::{with_timeout, Duration, Timer};

/// An adaptor from the `cyw43` Wifi controller API to the `rs-matter` Wifi controller API
pub struct Cyw43WifiController<'a>(
    IfMutex<Control<'a>>,
    Mutex<Cell<bool>>,
    // The RSSI as of the last connection check, as `Control::get_rssi` is async
    Mutex<Cell<Option<i8>>>,
);

impl<'a> Cyw43WifiController<'a> {
    /// Create a new instance of the `Cyw43WifiController` type.
    ///
    /// # Arguments
    /// - `controller` - The `cyw43` Wifi controller instance.
    pub const fn new(controller: Control<'a>) -> Self {
        Self(
            IfMutex::new(controller),
            Mutex::new(Cell::new(false)),
            Mutex::new(Cell::new(None)),
        )
    }
}

impl NetCtl for Cyw43WifiController<'_> {
    fn net_type(&self) -> NetworkType {
        NetworkType::Wifi
    }

    async fn scan<F>(&self, network: Option<&[u8]>, mut f: F) -> Result<(), NetCtlError>
    where
        F: FnMut(&NetworkScanInfo) -> Result<(), Error>,
    {
        info!("Wifi scan request");

        let mut ctl = self.0.lock().await;

        let mut scan_options = ScanOptions::default();
        //scan_options.scan_type = ScanType::Active;

        if let Some(network) = network {
            scan_options.ssid = Some(unwrap!(core::str::from_utf8(network)
                .unwrap_or("???")
                .try_into()));
        }

        let mut scanner = ctl.scan(scan_options).await;

        info!("Wifi scan started");

        while let Some(ap) = scanner.next().await {
            if ap.ssid_len > 0 {
                f(&NetworkScanInfo::Wifi {
                    ssid: &ap.ssid[..ap.ssid_len as _],
                    bssid: &ap.bssid,
                    channel: ap.chanspec,
                    rssi: ap.rssi as _,
                    band: WiFiBandEnum::V2G4, // cyw43 only supports 2.4GHz
                    security: WiFiSecurityBitmap::WPA_2_PERSONAL, // TODO
                })?;
            } else {
                info!(
                    "Skipping scan result for a hidden network {}",
                    Bytes(&ap.bssid)
                );
            }
        }

        info!("Wifi scan complete");

        Ok(())
    }

    async fn connect(&self, creds: &WirelessCreds<'_>) -> Result<(), NetCtlError> {
        let WirelessCreds::Wifi { ssid, pass } = creds else {
            return Err(NetCtlError::Other(ErrorCode::InvalidAction.into()));
        };

        let ssid = core::str::from_utf8(ssid).unwrap_or("???");

        info!("Wifi connect request for SSID {}", ssid);

        let mut ctl = self.0.lock().await;

        ctl.leave().await;
        self.1.lock(|connected| connected.set(false));
        self.2.lock(|rssi| rssi.set(None));
        info!("Disconnected from current Wifi AP (if any)");

        join_with_retry(&mut ctl, ssid, pass).await?;

        self.1.lock(|connected| {
            info!("Wifi state updated: {} -> {}", connected.get(), true);
            connected.set(true)
        });

        info!("Wifi connected");

        info!("Wifi connect complete");

        Ok(())
    }
}

impl NetChangeNotif for Cyw43WifiController<'_> {
    async fn wait_changed(&self) {
        let fetch_connected = || async {
            let mut ctl = self.0.lock().await;

            // TODO: Cyw43 Control does not have a way to check if we are connected or not
            // Need to upstream a way to check that or else we cannot detect Wifi disconnection events
            let new_connected = self.1.lock(|connected| connected.get());

            let rssi = if new_connected {
                Some(ctl.get_rssi().await.clamp(-120, 0) as i8)
            } else {
                None
            };
            self.2.lock(|cached| cached.set(rssi));

            self.1.lock(|connected| {
                if connected.get() != new_connected {
                    warn!(
                        "Wifi state changed: {} -> {}",
                        connected.get(),
                        new_connected
                    );

                    connected.set(new_connected);
                    true
                } else {
                    false
                }
            })
        };

        loop {
            if fetch_connected().await {
                return;
            }

            // Cyw43 does not have any means to wait on a state change - nor it has any means to detect disconnection -
            // so here we just wait for 2 seconds
            Timer::after(Duration::from_secs(2)).await;
        }
    }
}

impl WirelessDiag for Cyw43WifiController<'_> {
    fn connected(&self) -> Result<bool, Error> {
        Ok(self.1.lock(|connected| connected.get()))
    }
}

impl WifiDiag for Cyw43WifiController<'_> {
    fn bssid(&self, f: &mut dyn FnMut(Option<&[u8]>) -> Result<(), Error>) -> Result<(), Error> {
        f(None)
    }

    fn security_type(&self) -> Result<Nullable<SecurityTypeEnum>, Error> {
        Ok(Nullable::none())
    }

    fn wi_fi_version(&self) -> Result<Nullable<WiFiVersionEnum>, Error> {
        Ok(Nullable::none())
    }

    fn channel_number(&self) -> Result<Nullable<u16>, Error> {
        Ok(Nullable::none())
    }

    fn rssi(&self) -> Result<Nullable<i8>, Error> {
        Ok(self
            .2
            .lock(|rssi| rssi.get())
            .map(Nullable::some)
            .unwrap_or(Nullable::none()))
    }
}

const JOIN_ROUNDS: usize = 2;
const JOIN_TIMEOUT: Duration = Duration::from_secs(10);
const JOIN_RETRY_DELAY: Duration = Duration::from_millis(500);

/// CYW43 can transiently fail a join right after `leave()` or while BLE coex is active,
/// and some WPA2-only APs reject WPA2/WPA3 SAE, so retry and fall back to WPA2.
async fn join_with_retry(
    ctl: &mut Control<'_>,
    ssid: &str,
    pass: &[u8],
) -> Result<(), NetCtlError> {
    // Matter sends an empty passphrase for an open network
    let auths: &[JoinAuth] = if pass.is_empty() {
        &[JoinAuth::Open]
    } else {
        &[JoinAuth::Wpa2Wpa3, JoinAuth::Wpa2]
    };
    let attempts = auths
        .iter()
        .copied()
        .cycle()
        .take(auths.len() * JOIN_ROUNDS);

    let mut last_err = NetCtlError::OtherConnectionFailure;
    for (n, auth) in attempts.enumerate() {
        if n > 0 {
            Timer::after(JOIN_RETRY_DELAY).await;
        }

        // cyw43's join waits on firmware events with no deadline; it is cancel-safe
        let Ok(result) = with_timeout(JOIN_TIMEOUT, ctl.join(ssid, join_options(auth, pass))).await
        else {
            warn!("Wifi join attempt {} ({:?}) timed out", n + 1, auth);
            last_err = NetCtlError::OtherConnectionFailure;
            continue;
        };
        let Err(e) = result else {
            return Ok(());
        };

        warn!(
            "Wifi join attempt {} ({:?}) failed: {:?}",
            n + 1,
            auth,
            debug2format!(e)
        );
        let permanent = is_permanent(auth, &e);
        last_err = to_ctl_err(e);
        if permanent {
            break;
        }
    }

    error!("Wifi join failed: {:?}", debug2format!(last_err));
    Err(last_err)
}

fn join_options(auth: JoinAuth, pass: &[u8]) -> JoinOptions<'_> {
    if auth == JoinAuth::Open {
        return JoinOptions::new_open();
    }
    let mut opts = JoinOptions::new(pass);
    opts.auth = auth;
    opts
}

/// `InvalidPassphrase` is cyw43's local length check. An auth failure under plain WPA2 means a
/// wrong password; under WPA2/WPA3 it may be an AP rejecting SAE, so the WPA2 attempt still runs.
fn is_permanent(auth: JoinAuth, e: &JoinError) -> bool {
    match e {
        JoinError::InvalidPassphrase => true,
        JoinError::AuthenticationFailure => auth == JoinAuth::Wpa2,
        _ => false,
    }
}

fn to_ctl_err(e: JoinError) -> NetCtlError {
    match e {
        JoinError::NetworkNotFound => NetCtlError::NetworkNotFound,
        JoinError::AuthenticationFailure | JoinError::InvalidPassphrase => NetCtlError::AuthFailure,
        _ => NetCtlError::OtherConnectionFailure,
    }
}
