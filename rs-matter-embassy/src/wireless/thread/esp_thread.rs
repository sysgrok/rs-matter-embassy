use openthread_driver_esp::{EspRadio, Ieee802154};

use rs_matter::persist::KvBlobStoreAccess;

use crate::matter::crypto::CryptoRng;
use crate::matter::error::Error;
use crate::ot::OtNetCtl;
use crate::stack::wireless::{
    GattDriver, GattTask, ThreadCoexDriver, ThreadCoexTask, ThreadDriver, ThreadTask,
};
use crate::wireless::esp::EspGattPeripheral;

use super::EmbassyThread;

/// The Thread and BLE radio of the ESP32 family of chips.
pub struct EspThreadRadio<'d> {
    radio_peripheral: esp_hal::peripherals::IEEE802154<'d>,
    bt_peripheral: esp_hal::peripherals::BT<'d>,
    rx_queue_size: Option<usize>,
}

impl<'d> EspThreadRadio<'d> {
    /// Create a new instance of the `EspThreadRadio` type.
    ///
    /// # Arguments
    /// - `peripheral` - The Thread radio peripheral instance.
    pub fn new(
        radio_peripheral: esp_hal::peripherals::IEEE802154<'d>,
        bt_peripheral: esp_hal::peripherals::BT<'d>,
    ) -> Self {
        Self {
            radio_peripheral,
            bt_peripheral,
            rx_queue_size: None,
        }
    }

    /// Override the esp-radio 802.15.4 receive-queue depth (frames buffered
    /// before drops). Defaults to the `openthread-driver-esp` crate's default; raise it
    /// (e.g. 200) for bursty Matter commissioning / SRP load.
    #[must_use]
    pub fn with_rx_queue_size(mut self, rx_queue_size: usize) -> Self {
        self.rx_queue_size = Some(rx_queue_size);
        self
    }

    /// The IEEE EUI-64 of the chip's IEEE 802.15.4 radio, derived from the factory eFuse MAC
    /// address the way ESP-IDF does it (`esp_read_mac` with `ESP_MAC_IEEE802154`): the base
    /// MAC's OUI, the two `MAC_EXT` eFuse bytes, then the base MAC's device bytes - e.g.
    /// `60:55:f9` + `ff:fe` + `f7:2c:a2`.
    ///
    /// Stable across reboots, unlike a random one. OpenThread uses it as the factory-assigned
    /// EUI-64, e.g. for the Joiner ID and in network diagnostics. The SRP host name and the
    /// hardware address the node reports do not depend on it: they use the Thread extended
    /// address, which is random and persisted with the OpenThread settings.
    pub fn ieee_eui64() -> [u8; 8] {
        let base = esp_hal::efuse::base_mac_address();
        let base = base.as_bytes();
        // `MAC_EXT` is stored in big endian, like the base MAC
        let ext = esp_hal::efuse::read_field_le::<u16>(esp_hal::efuse::MAC_EXT).to_be_bytes();

        [
            base[0], base[1], base[2], ext[0], ext[1], base[3], base[4], base[5],
        ]
    }
}

impl<K, C> ThreadDriver for EmbassyThread<'_, EspThreadRadio<'_>, K, C>
where
    K: KvBlobStoreAccess,
    C: CryptoRng + Copy,
{
    type NetCtl<'a>
        = &'a OtNetCtl<'a>
    where
        Self: 'a;

    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: ThreadTask,
    {
        let radio = create_radio(
            self.radio.radio_peripheral.reborrow(),
            self.radio.rx_queue_size,
        );

        self.runner.run(radio, task).await
    }
}

impl<K, C> ThreadCoexDriver for EmbassyThread<'_, EspThreadRadio<'_>, K, C>
where
    K: KvBlobStoreAccess,
    C: CryptoRng + Copy,
{
    async fn run<A>(&mut self, task: A) -> Result<(), Error>
    where
        A: ThreadCoexTask,
    {
        // The BLE controller is created (and the `esp-radio` BLE stack initialized) only while
        // the task actually runs BLE - see `EspGattPeripheral`.
        let gatt = EspGattPeripheral::new(
            self.radio.bt_peripheral.reborrow(),
            self.runner.ble_rand(),
            self.runner.ble_context(),
        );

        let radio = create_radio(
            self.radio.radio_peripheral.reborrow(),
            self.radio.rx_queue_size,
        );

        self.runner.run_coex(radio, gatt, task).await
    }
}

impl<K, C> GattDriver for EmbassyThread<'_, EspThreadRadio<'_>, K, C>
where
    C: CryptoRng + Copy,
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

fn create_radio(
    peripheral: esp_hal::peripherals::IEEE802154<'_>,
    rx_queue_size: Option<usize>,
) -> EspRadio<'_> {
    let radio = EspRadio::new(unwrap!(Ieee802154::new(peripheral)));

    match rx_queue_size {
        Some(rx_queue_size) => radio.with_rx_queue_size(rx_queue_size),
        None => radio,
    }
}
