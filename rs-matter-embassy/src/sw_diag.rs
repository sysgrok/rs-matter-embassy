//! Software Diagnostics: the heap, and the call stacks of the executors as the cluster's threads.
//!
//! Embassy tasks share the call stack of the executor that polls them, so the cluster reports
//! call stacks rather than tasks. An interrupt executor runs on the stack of what it interrupts,
//! which is the main stack on the supported chips.
//!
//! With the `executor-trace` feature, the `trace` module also keeps how busy each executor is,
//! and the polls of each task.

use crate::matter::dm::clusters::sw_diag::{SwDiag, ThreadMetric};
use crate::matter::error::Error;
use crate::matter::utils::sync::MaybeSendSync;

pub use stack::CallStack;

#[cfg(feature = "esp")]
pub mod esp;
mod stack;
#[cfg(feature = "executor-trace")]
pub mod trace;

/// The heap, as Software Diagnostics reports it.
pub trait Heap: MaybeSendSync {
    /// The free bytes.
    fn free(&self) -> usize;

    /// The used bytes.
    fn used(&self) -> usize;

    /// The most bytes ever used, if the heap keeps track.
    fn used_max(&self) -> Option<usize>;
}

impl<T> Heap for &T
where
    T: Heap,
{
    fn free(&self) -> usize {
        (*self).free()
    }

    fn used(&self) -> usize {
        (*self).used()
    }

    fn used_max(&self) -> Option<usize> {
        (*self).used_max()
    }
}

/// No heap.
impl Heap for () {
    fn free(&self) -> usize {
        0
    }

    fn used(&self) -> usize {
        0
    }

    fn used_max(&self) -> Option<usize> {
        None
    }
}

/// A `SwDiag` over the heap `H` and the call `stacks`, each reported as a thread.
///
/// `ResetWatermarks` repaints the stack it runs on; the others, and the heap, keep their
/// watermarks.
pub struct EmbassySwDiag<'a, H> {
    heap: H,
    stacks: &'a [&'a CallStack],
}

impl<'a, H> EmbassySwDiag<'a, H> {
    /// Create a new instance of the `EmbassySwDiag` type.
    pub const fn new(heap: H, stacks: &'a [&'a CallStack]) -> Self {
        Self { heap, stacks }
    }
}

impl<H> SwDiag for EmbassySwDiag<'_, H>
where
    H: Heap,
{
    fn current_heap_free(&self) -> Result<u64, Error> {
        Ok(self.heap.free() as _)
    }

    fn current_heap_used(&self) -> Result<u64, Error> {
        Ok(self.heap.used() as _)
    }

    fn current_heap_high_watermark(&self) -> Result<u64, Error> {
        Ok(self.heap.used_max().unwrap_or(0) as _)
    }

    fn thread_metrics(
        &self,
        visit: &mut dyn FnMut(&ThreadMetric<'_>) -> Result<(), Error>,
    ) -> Result<(), Error> {
        for (index, stack) in self.stacks.iter().enumerate() {
            visit(&ThreadMetric {
                id: index as _,
                name: Some(stack.name()),
                stack_free_current: stack.free_current().map(|free| free as _),
                stack_free_minimum: stack.free_minimum().map(|free| free as _),
                stack_size: Some(stack.size() as _),
            })?;
        }

        Ok(())
    }

    fn reset_watermarks(&self) -> Result<(), Error> {
        for stack in self.stacks {
            stack.paint();
        }

        Ok(())
    }
}
