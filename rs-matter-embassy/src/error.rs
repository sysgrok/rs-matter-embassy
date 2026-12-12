#[cfg(any(feature = "embassy-net", feature = "openthread"))]
use rs_matter::error::{Error, ErrorCode};
use rs_matter::persist::{PersistError, PersistErrorCode};

use sequential_storage::Error as SError;

/// Converts a `sequential_storage` error to an `rs-matter` persistence error
pub fn to_persist_error<E>(err: SError<E>) -> PersistError {
    // TODO: Capture the backtrace and the original error
    match err {
        SError::FullStorage | SError::ItemTooBig => PersistErrorCode::NoSpace.into(),
        SError::BufferTooSmall(_) => PersistErrorCode::BufferTooSmall.into(),
        _ => PersistErrorCode::Io.into(),
    }
}

/// Converts an `esp-nvs` error to an `rs-matter` persistence error
#[cfg(feature = "esp-nvs")]
pub(crate) fn to_nvs_error(err: esp_nvs::error::Error) -> PersistError {
    warn!("NVS error: {:?}", debug2format!(err));

    match err {
        esp_nvs::error::Error::FlashFull
        | esp_nvs::error::Error::PageFull
        | esp_nvs::error::Error::TooManyNamespaces => PersistErrorCode::NoSpace.into(),
        _ => PersistErrorCode::Io.into(),
    }
}

/// Converts an error of the IP stack (`embassy-net` or `openthread`) to an `rs-matter` error
#[cfg(any(feature = "embassy-net", feature = "openthread"))]
pub(crate) fn to_net_error<E: core::fmt::Debug>(err: E) -> Error {
    warn!("Network error: {:?}", debug2format!(err));

    ErrorCode::StdIoError.into()
}
