//! Tests for `TroubleBtpGattService`, on a `trouble-host` stack built by the application

#![cfg(feature = "trouble")]

use core::convert::Infallible;
use core::fmt::{self, Display};
use core::future::{pending, Future};
use core::pin::pin;
use core::task::{Context, Waker};

use bt_hci::controller::ExternalController;
use bt_hci::transport::{PacketToController, PacketToHost, Transport};
use bt_hci::ReadHciError;

use embedded_io::{ErrorKind, ErrorType};

use rs_matter_embassy::ble::{TroubleBtpGattService, TroubleBtpGattServiceContext};
use rs_matter_embassy::matter::dm::devices::test::TEST_DEV_DET;
use rs_matter_embassy::matter::transport::network::btp::{AdvData, Btp};
use rs_matter_embassy::matter::utils::futures::select;
use rs_matter_embassy::stack::ble::GattPeripheral;

use trouble_host::prelude::DefaultPacketPool;
use trouble_host::HostResources;

/// An HCI transport which takes every packet, and never answers
struct Silent;

#[derive(Debug)]
struct SilentError;

impl Display for SilentError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "silent transport error")
    }
}

impl core::error::Error for SilentError {}

impl embedded_io::Error for SilentError {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

impl From<ReadHciError<Infallible>> for SilentError {
    fn from(_: ReadHciError<Infallible>) -> Self {
        Self
    }
}

impl ErrorType for Silent {
    type Error = SilentError;
}

impl Transport for Silent {
    async fn read<'a, P: PacketToHost<'a>>(&self, _rx: &'a mut [u8]) -> Result<P, Self::Error> {
        pending().await
    }

    async fn write<P: PacketToController>(&self, _tx: &P) -> Result<(), Self::Error> {
        Ok(())
    }
}

/// The service starts, also a second time, on a stack with room for connections of the application
#[test]
fn service_runs_on_application_stack() {
    let mut resources = HostResources::<DefaultPacketPool, 3, 6>::new();
    let stack = trouble_host::new(ExternalController::<_, 10>::new(Silent), &mut resources).build();
    let mut runner = stack.runner();

    let context = TroubleBtpGattServiceContext::new();
    let btp = Btp::new();
    let adv_data = AdvData::new(&TEST_DEV_DET, 3840);

    let mut cx = Context::from_waker(Waker::noop());

    for _ in 0..2 {
        let mut service = TroubleBtpGattService::new(stack.peripheral(), &context);

        let mut run = pin!(select(
            runner.run(),
            run_gatt(&mut service, &btp, &adv_data)
        ));

        // The controller never answers, so neither the host nor the service gets anywhere,
        // but the service has not failed either
        assert!(run.as_mut().poll(&mut cx).is_pending());
    }
}

async fn run_gatt<G>(mut gatt: G, btp: &Btp, adv_data: &AdvData) -> Result<(), ()>
where
    G: GattPeripheral,
{
    gatt.run(btp, "BT", adv_data).await.map_err(|_| ())
}
