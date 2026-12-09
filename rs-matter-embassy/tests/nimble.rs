//! Tests for `NimbleBtpGattService`, on a `nimble-rs` host built by the application

#![cfg(feature = "nimble")]

use core::future::Future;
use core::pin::pin;
use core::task::{Context, Waker};

use nimble_rs::gap::GapEvent;
use nimble_rs::gatt::server::{BleGattRegister, GattsEvent};
use nimble_rs::{gatt_services, Ble, BleError, BleUuid};

use rs_matter_embassy::ble::{
    NimbleBtpGattContext, NimbleBtpGattService, BTP_C1_UUID, BTP_C2_UUID, BTP_C3_UUID,
    BTP_SERVICE_UUID,
};
use rs_matter_embassy::matter::dm::devices::test::TEST_DEV_DET;
use rs_matter_embassy::matter::transport::network::btp::{AdvData, Btp};
use rs_matter_embassy::stack::ble::GattPeripheral;

/// A characteristic of the application
const APP_UUID: BleUuid = BleUuid::uuid16(0xFFF0);
const APP_CHR_UUID: BleUuid = BleUuid::uuid16(0xFFF1);

gatt_services!(SERVICES {
    primary(BTP_SERVICE_UUID) {
        chr(BTP_C1_UUID, Write);
        chr(BTP_C2_UUID, Indicate);
        chr(BTP_C3_UUID, Read);
    }
    primary(APP_UUID) {
        chr(APP_CHR_UUID, Read);
    }
});

/// The service starts on a host of the application with a service of its own, takes the
/// registration of the BTP characteristics, and gives back the events of the application
#[test]
fn service_runs_on_application_host() {
    let context = NimbleBtpGattContext::new();
    let btp = Btp::new();
    let adv_data = AdvData::new(&TEST_DEV_DET, 3840);

    let on_host = |event| context.on_host_event(event);
    let on_gap = |event: GapEvent<'_>| context.on_gap_event(event).unwrap_or(0);
    let on_gatts = |event: GattsEvent<'_>| context.on_gatts_event(event).unwrap_or(0);

    let ble = Ble::new_with_services(&SERVICES).unwrap();

    ble.host_subscribe(&on_host);
    ble.gap_subscribe(&on_gap);
    ble.gatts_subscribe(&on_gatts);

    for (uuid, ours) in [
        (BTP_C1_UUID, true),
        (BTP_C2_UUID, true),
        (BTP_C3_UUID, true),
        (APP_CHR_UUID, false),
    ] {
        let event = GattsEvent::Register(BleGattRegister::Characteristic {
            uuid,
            def_handle: 1,
            val_handle: 2,
        });

        assert_eq!(context.on_gatts_event(event).is_ok(), ours);
    }

    let mut service = NimbleBtpGattService::new(&ble, &context);
    let mut run = pin!(run_gatt(&mut service, &btp, &adv_data));

    // The host is not run, so it never syncs, and the service does not advertise
    let mut cx = Context::from_waker(Waker::noop());
    assert!(run.as_mut().poll(&mut cx).is_pending());

    // So a connection is one of the application, e.g. of its central role
    let connect = GapEvent::Connect {
        conn_handle: 1,
        status: Ok(()),
    };
    assert!(context.on_gap_event(connect).is_err());

    let disconnect = GapEvent::Disconnect {
        conn_handle: 1,
        reason: BleError::new(0),
    };
    assert!(context.on_gap_event(disconnect).is_err());

    let mtu = GapEvent::Mtu {
        conn_handle: 1,
        value: 247,
    };
    assert!(context.on_gap_event(mtu).is_err());
}

async fn run_gatt<G>(mut gatt: G, btp: &Btp, adv_data: &AdvData) -> Result<(), ()>
where
    G: GattPeripheral,
{
    gatt.run(btp, "BT", adv_data).await.map_err(|_| ())
}
