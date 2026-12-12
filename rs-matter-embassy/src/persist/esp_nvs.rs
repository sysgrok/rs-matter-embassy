//! `EspNvsKvBlobStore`: a `KvBlobStore` over an NVS partition in the format of ESP-IDF, with the `esp-nvs` crate

extern crate alloc;

use core::ops::Range;

use alloc::vec::Vec;

use embedded_storage::nor_flash::{ErrorType, NorFlash, ReadNorFlash};

use esp_nvs::error::Error as NvsError;
use esp_nvs::platform::{software_crc32, Crc};
use esp_nvs::{Key, Nvs, MAX_KEY_LENGTH};

use rs_matter::error::{Error, ErrorCode};
use rs_matter::persist::{KvBlobStore, PersistError, PersistErrorCode};

use crate::error::to_nvs_error;

/// The namespace `rs-matter-espidf` keeps the state of `rs-matter` in (`EspKvBlobStore::new_default`)
pub const ESP_IDF_MATTER_NAMESPACE: &str = "esp-idf-matter";

/// A `KvBlobStore` over an NVS partition in the format of ESP-IDF, with the `esp-nvs` crate.
///
/// A blob is kept under its key in four hex digits, as `rs-matter-espidf` keeps it, so that a node
/// moving from ESP-IDF finds its state in the same partition and namespace.
pub struct EspNvsKvBlobStore<F>
where
    F: NorFlash,
{
    nvs: Nvs<NvsFlash<F>>,
    namespace: Key,
}

impl<F> EspNvsKvBlobStore<F>
where
    F: NorFlash,
{
    /// Open the NVS partition at `flash_range` of `flash`, keeping the blobs in `namespace`, of at
    /// most 15 bytes.
    pub fn new(flash: F, flash_range: Range<u32>, namespace: &str) -> Result<Self, Error> {
        if namespace.is_empty() || namespace.len() > MAX_KEY_LENGTH {
            return Err(ErrorCode::InvalidData.into());
        }

        let nvs = Nvs::new(flash_range.start as _, flash_range.len(), NvsFlash(flash))
            .map_err(to_nvs_error)?;

        Ok(Self {
            nvs,
            namespace: Key::from_str(namespace),
        })
    }

    /// Remove every blob of the namespace, except those whose keys `keep` keeps, as a factory
    /// reset does. An entry of the namespace whose key is not one of this store's goes too.
    pub fn remove_all(&mut self, keep: impl Fn(u16) -> bool) -> Result<(), Error> {
        // Collected first: deleting while iterating may skip entries.
        let mut doomed = Vec::new();

        for entry in self.nvs.keys() {
            let (namespace, key) = entry.map_err(to_nvs_error)?;

            if namespace == self.namespace && !Self::parse(&key).is_some_and(&keep) {
                doomed.push(key);
            }
        }

        for key in &doomed {
            self.nvs
                .delete(&self.namespace, key)
                .map_err(to_nvs_error)?;
        }

        debug!("Removed {} entries", doomed.len());

        Ok(())
    }

    fn key(key: u16) -> Key {
        const DIGITS: &[u8; 16] = b"0123456789abcdef";

        let mut hex = [0; 4];

        for (index, digit) in hex.iter_mut().enumerate() {
            *digit = DIGITS[((key >> (12 - 4 * index)) & 0xf) as usize];
        }

        Key::from_array(&hex)
    }

    /// The key of a blob of this store, from its NVS key.
    fn parse(key: &Key) -> Option<u16> {
        let key = key.as_str();

        (key.len() == 4)
            .then(|| u16::from_str_radix(key, 16).ok())
            .flatten()
    }
}

impl<F> KvBlobStore for EspNvsKvBlobStore<F>
where
    F: NorFlash,
{
    fn load<'a>(&mut self, key: u16, buf: &'a mut [u8]) -> Result<Option<&'a [u8]>, PersistError> {
        let data: Vec<u8> = match self.nvs.get(&self.namespace, &Self::key(key)) {
            Ok(data) => data,
            Err(NvsError::KeyNotFound | NvsError::NamespaceNotFound) => {
                debug!("Blob {}: not found", key);
                return Ok(None);
            }
            Err(err) => return Err(to_nvs_error(err)),
        };

        let buf = buf
            .get_mut(..data.len())
            .ok_or(PersistErrorCode::BufferTooSmall)?;

        buf.copy_from_slice(&data);

        debug!("Blob {}: loaded {} bytes", key, data.len());

        Ok(Some(buf))
    }

    fn store(&mut self, key: u16, data: &[u8], _buf: &mut [u8]) -> Result<(), PersistError> {
        self.nvs
            .set(&self.namespace, &Self::key(key), data)
            .map_err(to_nvs_error)?;

        debug!("Blob {}: stored {} bytes", key, data.len());

        Ok(())
    }

    fn remove(&mut self, key: u16, _buf: &mut [u8]) -> Result<(), PersistError> {
        self.nvs
            .delete(&self.namespace, &Self::key(key))
            .map_err(to_nvs_error)?;

        debug!("Blob {}: removed", key);

        Ok(())
    }
}

/// A NOR flash with the CRC that `esp-nvs` needs: its software one.
struct NvsFlash<F>(F);

impl<F> ErrorType for NvsFlash<F>
where
    F: ErrorType,
{
    type Error = F::Error;
}

impl<F> ReadNorFlash for NvsFlash<F>
where
    F: ReadNorFlash,
{
    const READ_SIZE: usize = F::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        self.0.read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.0.capacity()
    }
}

impl<F> NorFlash for NvsFlash<F>
where
    F: NorFlash,
{
    const WRITE_SIZE: usize = F::WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.0.erase(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.0.write(offset, bytes)
    }
}

impl<F> Crc for NvsFlash<F> {
    fn crc32(init: u32, data: &[u8]) -> u32 {
        software_crc32(init, data)
    }
}
