//! Tests for `EspNvsKvBlobStore`, on a RAM NOR flash
//!
//! `data/esp-idf-nvs.bin` is a 16 KB NVS partition made by ESP-IDF v5.5.6's generator
//! (`python -m esp_idf_nvs_partition_gen generate matter.csv esp-idf-nvs.bin 0x4000`, format V2)
//! with these blobs:
//! - namespace `esp-idf-matter`: `0001` = 01 02 03 04 05; `0104` = 00..=FF, then 00..=2B (300 bytes);
//!   `1000` = `(i * 7 + 3) & 0xff` for `i` in `0..5000`, which spans two pages
//! - namespace `other`: `0001` = FF

#![cfg(feature = "esp-nvs")]

use std::cell::RefCell;
use std::rc::Rc;

use embedded_storage::nor_flash::{ErrorType, NorFlash, ReadNorFlash};

use esp_nvs::mem_flash::MemFlash;

use rs_matter_embassy::matter::error::ErrorCode;
use rs_matter_embassy::matter::persist::KvBlobStore;
use rs_matter_embassy::persist::{EspNvsKvBlobStore, ESP_IDF_MATTER_NAMESPACE};

const IMAGE: &[u8] = include_bytes!("data/esp-idf-nvs.bin");

/// A RAM NOR flash whose clones share the same memory, so that a store can be opened again
#[derive(Clone)]
struct Flash(Rc<RefCell<MemFlash>>);

impl Flash {
    fn new(flash: MemFlash) -> Self {
        Self(Rc::new(RefCell::new(flash)))
    }

    fn store(&self, namespace: &str) -> EspNvsKvBlobStore<Flash> {
        let len = self.0.borrow().len() as u32;

        EspNvsKvBlobStore::new(self.clone(), 0..len, namespace).unwrap()
    }
}

impl ErrorType for Flash {
    type Error = <MemFlash as ErrorType>::Error;
}

impl ReadNorFlash for Flash {
    const READ_SIZE: usize = MemFlash::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        self.0.borrow_mut().read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.0.borrow().capacity()
    }
}

impl NorFlash for Flash {
    const WRITE_SIZE: usize = MemFlash::WRITE_SIZE;
    const ERASE_SIZE: usize = MemFlash::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.0.borrow_mut().erase(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.0.borrow_mut().write(offset, bytes)
    }
}

fn load(store: &mut impl KvBlobStore, key: u16) -> Option<Vec<u8>> {
    let mut buf = vec![0; 8192];

    store.load(key, &mut buf).unwrap().map(|data| data.to_vec())
}

#[test]
fn reads_what_esp_idf_wrote() {
    let flash = Flash::new(MemFlash::from_bytes(IMAGE.to_vec()));

    let mut store = flash.store(ESP_IDF_MATTER_NAMESPACE);

    let medium: Vec<u8> = (0..=255).chain(0..44).collect();
    let large: Vec<u8> = (0..5000u32).map(|i| ((i * 7 + 3) & 0xff) as u8).collect();

    assert_eq!(load(&mut store, 0x0001), Some(vec![1, 2, 3, 4, 5]));
    assert_eq!(load(&mut store, 0x0104), Some(medium));
    assert_eq!(load(&mut store, 0x1000), Some(large));
    assert_eq!(load(&mut store, 0x0002), None);

    drop(store);

    let mut other = flash.store("other");

    assert_eq!(load(&mut other, 0x0001), Some(vec![0xff]));
    assert_eq!(load(&mut other, 0x0104), None);
}

#[test]
fn stores_loads_and_removes() {
    let flash = Flash::new(MemFlash::new(4));
    let mut buf = vec![0; 8192];

    let mut store = flash.store(ESP_IDF_MATTER_NAMESPACE);

    assert_eq!(load(&mut store, 0x0001), None);

    store.store(0x0001, &[1, 2, 3], &mut buf).unwrap();
    store.store(0x0002, &[0x55; 3000], &mut buf).unwrap();
    store.store(0x0001, &[4, 5], &mut buf).unwrap();

    assert_eq!(load(&mut store, 0x0001), Some(vec![4, 5]));
    assert_eq!(load(&mut store, 0x0002), Some(vec![0x55; 3000]));

    store.remove(0x0002, &mut buf).unwrap();
    store.remove(0x0003, &mut buf).unwrap();

    assert_eq!(load(&mut store, 0x0002), None);

    drop(store);

    let mut store = flash.store(ESP_IDF_MATTER_NAMESPACE);

    assert_eq!(load(&mut store, 0x0001), Some(vec![4, 5]));
    assert_eq!(load(&mut store, 0x0002), None);
}

#[test]
fn removes_all_but_what_it_keeps() {
    let flash = Flash::new(MemFlash::from_bytes(IMAGE.to_vec()));

    let mut store = flash.store(ESP_IDF_MATTER_NAMESPACE);

    store.remove_all(|key| key == 0x1000).unwrap();

    assert_eq!(load(&mut store, 0x0001), None);
    assert_eq!(load(&mut store, 0x0104), None);
    assert!(load(&mut store, 0x1000).is_some());

    drop(store);

    // Another namespace keeps its blobs.
    let mut other = flash.store("other");

    assert_eq!(load(&mut other, 0x0001), Some(vec![0xff]));
}

#[test]
fn refuses_a_short_buffer() {
    let flash = Flash::new(MemFlash::new(4));
    let mut buf = vec![0; 8192];

    let mut store = flash.store(ESP_IDF_MATTER_NAMESPACE);

    store.store(0x0001, &[1, 2, 3], &mut buf).unwrap();

    let err = store.load(0x0001, &mut [0; 2]).unwrap_err();

    assert_eq!(err.code(), ErrorCode::BufferTooSmall);
}

#[test]
fn refuses_a_long_namespace() {
    let flash = Flash::new(MemFlash::new(4));

    assert!(EspNvsKvBlobStore::new(flash, 0..4 * 4096, "sixteen-bytes-ns").is_err());
}
