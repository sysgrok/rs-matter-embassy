//! A call stack, painted so that the deepest it went can be measured.

use core::cell::Cell;
use core::hint::black_box;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

use crate::matter::utils::sync::blocking::Mutex;

/// The word the unused part of a stack is painted with.
const PAINT: u32 = 0xa5a5_a5a5;

/// How far below the caller's frame painting stops, to stay clear of the frames it uses itself.
const MARGIN: usize = 1024;

/// The words painted in one critical section, to keep the interrupt latency short.
const CHUNK: usize = 256;

/// A call stack: the memory from `bottom` up to `top`, which the stack grows down into.
pub struct CallStack {
    name: &'static str,
    bottom: *const u32,
    top: *const u32,
    painted: Mutex<Cell<bool>, CriticalSectionRawMutex>,
}

// SAFETY: the pointers are only used as addresses, for volatile reads of the stack and for
// painting it from code that runs on it.
unsafe impl Send for CallStack {}
unsafe impl Sync for CallStack {}

impl CallStack {
    /// The call stack `name`, from `bottom` up to `top`.
    ///
    /// # Safety
    ///
    /// `bottom..top` must be a call stack, with both ends word-aligned, and hold nothing but the
    /// frames of the code running on it: e.g. no guard word that a watchpoint protects.
    pub const unsafe fn new(name: &'static str, bottom: *const u32, top: *const u32) -> Self {
        Self {
            name,
            bottom,
            top,
            painted: Mutex::new(Cell::new(false)),
        }
    }

    /// The stack's name.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// The stack's size, in bytes.
    pub fn size(&self) -> usize {
        self.top as usize - self.bottom as usize
    }

    /// Paint the part of the stack below the caller's frame, which [`Self::free_minimum`] then
    /// measures. Does nothing, returning `false`, if called from another stack.
    ///
    /// The deepest the stack went before counts as unused, so call it early: e.g. first thing in
    /// `main` for the main stack.
    #[inline(never)]
    pub fn paint(&self) -> bool {
        let sp = stack_pointer();

        if !self.contains(sp) {
            return false;
        }

        let end = sp.saturating_sub(MARGIN).max(self.bottom as usize);
        let mut at = self.bottom as usize;

        while at < end {
            let chunk_end = (at + CHUNK * 4).min(end);

            // An interrupt puts its frame below the stack pointer: none may run while the memory
            // there is painted. The mutex takes a critical section.
            self.painted.lock(|_| {
                while at < chunk_end {
                    // SAFETY: below the stack pointer and above `bottom`, so unused right now.
                    unsafe { (at as *mut u32).write_volatile(PAINT) };
                    at += 4;
                }
            });
        }

        self.painted.lock(|painted| painted.set(true));

        true
    }

    /// The bytes free below the caller's frame; `None` if called from another stack.
    pub fn free_current(&self) -> Option<usize> {
        let sp = stack_pointer();

        self.contains(sp).then(|| sp - self.bottom as usize)
    }

    /// The fewest bytes free since the stack was painted; `None` if it never was.
    pub fn free_minimum(&self) -> Option<usize> {
        if !self.painted.lock(Cell::get) {
            return None;
        }

        let mut at = self.bottom as usize;

        // SAFETY: inside the stack; volatile, as the code on it writes it.
        while at < self.top as usize && unsafe { (at as *const u32).read_volatile() } == PAINT {
            at += 4;
        }

        Some(at - self.bottom as usize)
    }

    fn contains(&self, sp: usize) -> bool {
        sp > self.bottom as usize && sp <= self.top as usize
    }
}

/// About where the stack pointer is: the address of a local in the caller's frame.
#[inline(always)]
fn stack_pointer() -> usize {
    let marker = 0u32;

    black_box(&marker) as *const u32 as usize
}
