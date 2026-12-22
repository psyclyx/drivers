//! Typed access to the section shared with the firmware.
//!
//! The memory may be cached by the CPU and is not coherent. Every read here
//! first drops the CPU's copy, and every write is handed over at once, so
//! no line stays dirty and no caller has to remember. That no line has two
//! writers is checked once, by [`discover`](super::layout::discover).

use hw::bits::Register;
use hw::{DmaBuffer, Reg};

/// A word the interface is made of.
pub(crate) trait Word: Copy {
    fn load<D: DmaBuffer>(d: &D, at: usize) -> Self;
    fn store<D: DmaBuffer>(self, d: &mut D, at: usize);
}
impl Word for u32 {
    #[inline]
    fn load<D: DmaBuffer>(d: &D, at: usize) -> Self {
        d.sync_for_cpu(at, 4);
        d.read_u32_le(at)
    }
    #[inline]
    fn store<D: DmaBuffer>(self, d: &mut D, at: usize) {
        d.write_u32_le(at, self);
        d.sync_for_device(at, 4);
    }
}
impl Word for u64 {
    #[inline]
    fn load<D: DmaBuffer>(d: &D, at: usize) -> Self {
        d.sync_for_cpu(at, 8);
        d.read_u64_le(at)
    }
    #[inline]
    fn store<D: DmaBuffer>(self, d: &mut D, at: usize) {
        d.write_u64_le(at, self);
        d.sync_for_device(at, 8);
    }
}

/// Read a field of the block at `block`.
#[inline]
pub(crate) fn get<D: DmaBuffer, T: Register<Raw: Word>>(d: &D, block: usize, reg: Reg<T>) -> T {
    T::from_raw(T::Raw::load(d, block + reg.offset))
}
/// Write a field of the block at `block`.
#[inline]
pub(crate) fn set<D: DmaBuffer, T: Register<Raw: Word>>(
    d: &mut D,
    block: usize,
    reg: Reg<T>,
    value: T,
) {
    value.raw().store(d, block + reg.offset);
}
