use embassy_net::Pool;

use esp_radio::wifi::{PowerSaveMode, WifiController, WifiError};

use crate::enet::EnetLegacyDriver;
use crate::matter::crypto::Rng;
use crate::matter::error::Error;
use crate::stack::wireless::{
    GattDriver, GattTask, WifiCoexDriver, WifiCoexTask, WifiDriver, WifiTask,
};
use crate::wifi::esp::EspWifiController;
use crate::wireless::esp::EspGattPeripheral;

use super::EmbassyWifi;

pub use esp_radio::wifi::scan::{ScanConfig, ScanTypeConfig};
pub use esp_radio::wifi::sta::ScanMethod;
pub use esp_radio::wifi::{ControllerConfig, Protocol, Protocols};

pub use crate::wifi::esp::WifiConfig;

/// The Wifi and BLE radio of the ESP32 family of chips.
pub struct EspWifiRadio<'d> {
    wifi_peripheral: esp_hal::peripherals::WIFI<'d>,
    bt_peripheral: esp_hal::peripherals::BT<'d>,
    wifi_config: WifiConfig,
    controller_config: ControllerConfig,
}

impl<'d> EspWifiRadio<'d> {
    /// Create a new instance of the `EspWifiRadio` type.
    ///
    /// # Arguments
    /// - `wifi_peripheral` - The Wifi peripheral instance.
    /// - `bt_peripheral` - The BT peripheral instance.
    pub fn new(
        wifi_peripheral: esp_hal::peripherals::WIFI<'d>,
        bt_peripheral: esp_hal::peripherals::BT<'d>,
    ) -> Self {
        Self {
            wifi_peripheral,
            bt_peripheral,
            wifi_config: WifiConfig::new(),
            controller_config: ControllerConfig::default(),
        }
    }

    /// Supply the ESP Wi-Fi configuration for scanning, 802.11 protocols, and station association.
    pub const fn with_wifi_config(mut self, wifi_config: WifiConfig) -> Self {
        self.wifi_config = wifi_config;
        self
    }

    /// Supply the configuration of the `esp-radio` Wi-Fi controller, such as how many buffers
    /// it has. During concurrent commissioning, its `sta_disconnected_pm` is turned off, so that
    /// BLE can advertise.
    pub fn with_controller_config(mut self, controller_config: ControllerConfig) -> Self {
        self.controller_config = controller_config;
        self
    }
}

impl<R, P> WifiDriver for EmbassyWifi<'_, EspWifiRadio<'_>, R, P>
where
    R: Rng + Copy,
    P: Pool,
{
    // The tasks get the controller by reference, so the chain net-ctl type is a reference too,
    // or the data model handler is compiled twice: for the operational task and for the others.
    type NetCtl<'a>
        = &'a crate::wifi::esp::EspWifiController<'a>
    where
        Self: 'a;

    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: WifiTask,
    {
        let controller = unwrap!(create_wifi_controller(
            self.radio.wifi_peripheral.reborrow(),
            self.radio.controller_config.clone(),
            false,
        ));

        let wifi = EspWifiController::new(controller).with_wifi_config(self.radio.wifi_config);

        self.runner
            .run(
                EnetLegacyDriver::new(esp_radio::wifi::Interface::station()),
                wifi,
                task,
            )
            .await
    }
}

impl<R, P> WifiCoexDriver for EmbassyWifi<'_, EspWifiRadio<'_>, R, P>
where
    R: Rng + Copy,
    P: Pool,
{
    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: WifiCoexTask,
    {
        let controller = unwrap!(create_wifi_controller(
            self.radio.wifi_peripheral.reborrow(),
            self.radio.controller_config.clone(),
            true,
        ));

        // The BLE controller is created (and the `esp-radio` BLE stack initialized) only while
        // the task actually runs BLE - see `EspGattPeripheral`.
        let gatt = EspGattPeripheral::new(
            self.radio.bt_peripheral.reborrow(),
            self.runner.ble_rand(),
            self.runner.ble_context(),
        );

        let wifi = EspWifiController::new(controller).with_wifi_config(self.radio.wifi_config);

        self.runner
            .run_coex(
                EnetLegacyDriver::new(esp_radio::wifi::Interface::station()),
                wifi,
                gatt,
                task,
            )
            .await
    }
}

impl<R, P> GattDriver for EmbassyWifi<'_, EspWifiRadio<'_>, R, P>
where
    R: Rng + Copy,
    P: Pool,
{
    async fn run<A>(&mut self, mut task: A) -> Result<(), Error>
    where
        A: GattTask,
    {
        task.run(EspGattPeripheral::new(
            self.radio.bt_peripheral.reborrow(),
            self.runner.ble_rand(),
            self.runner.ble_context(),
        ))
        .await
    }
}

/// Create the `esp-radio` Wi-Fi controller with `controller_config` and the settings which the
/// Matter stack needs on top, as `EspWifiRadio` does. E.g. for a `PreexistingWifiRadio`, with
/// `EspWifiController` over the controller as its network controller.
///
/// # Arguments
/// - `wifi_peripheral` - The Wifi peripheral instance.
/// - `controller_config` - The configuration of the controller.
/// - `ble` - Whether BLE runs at the same time as Wi-Fi, as during concurrent commissioning.
pub fn create_wifi_controller<'d>(
    wifi_peripheral: esp_hal::peripherals::WIFI<'d>,
    controller_config: ControllerConfig,
    ble: bool,
) -> Result<WifiController<'d>, WifiError> {
    // Wi-Fi power management while the station is disconnected starves the BLE controller:
    // BLE advertisements never go on air while Wi-Fi is up but not (yet) connected, which is
    // exactly the situation during concurrent commissioning. esp-radio hard-coded this to
    // `false` until esp-hal PR #6144, which made it configurable with the ESP-IDF default (`true`).
    let controller_config = if ble {
        controller_config.with_sta_disconnected_pm(false)
    } else {
        controller_config
    };

    let mut controller = WifiController::new(wifi_peripheral, controller_config)?;

    // esp32c6-specific - need to boost the power to get a good signal
    controller.set_power_saving(PowerSaveMode::None)?;

    // Since esp-hal PR #5706, esp-radio sets the max TX power to 20 (5dBm) instead of leaving
    // the ESP-IDF default of 80 (20dBm). With 5dBm, scans find few APs and connecting fails
    // with `AuthenticationExpired`, so restore the previous level.
    controller.set_max_tx_power(80)?;

    Ok(controller)
}
