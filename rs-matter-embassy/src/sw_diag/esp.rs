//! The main stack and the heap of the ESP32 chips.

use super::{CallStack, Heap};

/// Where the guard word sits above the bottom of the main stack, as `esp-rtos` reads it.
const GUARD_OFFSET: usize = match option_env!("ESP_HAL_CONFIG_STACK_GUARD_OFFSET") {
    Some(offset) => parse(offset),
    None => 60,
};

/// The main stack, which the thread-mode executor and the interrupts run on, from just above
/// its guard word.
///
/// [`CallStack::paint`] it first thing in `main`.
// SAFETY: the stack as esp-hal's linker script lays it out, without the words up to and including
// the guard word, which a watchpoint may protect.
pub static MAIN_STACK: CallStack = unsafe {
    CallStack::new(
        "main",
        (&raw const _stack_end_cpu0)
            .cast::<u8>()
            .wrapping_add(GUARD_OFFSET + 4)
            .cast(),
        &raw const _stack_start_cpu0,
    )
};

/// The heap of `esp-alloc`.
pub struct EspHeap;

impl Heap for EspHeap {
    fn free(&self) -> usize {
        let stats = esp_alloc::HEAP.stats();

        stats.size - stats.current_usage
    }

    fn used(&self) -> usize {
        esp_alloc::HEAP.stats().current_usage
    }

    fn used_max(&self) -> Option<usize> {
        Some(esp_alloc::HEAP.stats().max_usage)
    }
}

unsafe extern "C" {
    static _stack_start_cpu0: u32;
    static _stack_end_cpu0: u32;
}

const fn parse(value: &str) -> usize {
    let bytes = value.as_bytes();
    let mut value = 0;
    let mut index = 0;

    while index < bytes.len() {
        ::core::assert!(bytes[index].is_ascii_digit(), "not a number");

        value = value * 10 + (bytes[index] - b'0') as usize;
        index += 1;
    }

    value
}
