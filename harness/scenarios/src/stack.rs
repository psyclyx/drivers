//! Stack painting: a high-water mark for the boot stack and a guard that
//! turns an overflow into a scenario failure instead of silent corruption
//! of `.bss`, `.data` and `.rodata`, which sit right below it.
//!
//! The boot crate paints everything below its current stack pointer once,
//! before any scenario runs; [`run_all`](crate::run_all) checks the guard
//! after every scenario and reports the high-water mark at the end.

/// What unused stack holds.
const PAINT: u64 = 0x5afe_57ac_5afe_57ac;
/// The lowest bytes of the stack; a scenario that reaches them fails.
const GUARD: usize = 4096;
/// Headroom left unpainted below the painting function's own frame.
const MARGIN: usize = 4096;

/// A painted stack region `bottom..top`.
#[derive(Debug, Clone, Copy)]
pub struct StackGuard {
    bottom: usize,
    top: usize,
}

impl StackGuard {
    /// Paint `bottom..` up to a margin below the current stack pointer.
    ///
    /// # Safety
    ///
    /// `bottom..top` must be the stack this function runs on, 8-byte
    /// aligned, and nothing may live below the current stack pointer (no
    /// interrupt handler or other context uses this stack concurrently).
    #[inline(never)]
    pub unsafe fn paint(bottom: usize, top: usize) -> Self {
        let marker = 0u8;
        let sp = core::ptr::addr_of!(marker) as usize;
        let end = sp.saturating_sub(MARGIN) & !7;
        let mut p = bottom;
        while p < end {
            // SAFETY: `p` is inside `bottom..sp - MARGIN`, unused stack below
            // every live frame (the caller's promise), 8-byte aligned.
            unsafe { core::ptr::write_volatile(p as *mut u64, PAINT) };
            p += 8;
        }
        Self { bottom, top }
    }

    /// Lowest address whose paint has been overwritten.
    fn lowest_touched(&self) -> usize {
        let mut p = self.bottom;
        while p < self.top {
            // SAFETY: inside the stack region `paint` was given; reading a
            // word of it races with nothing (single CPU, no interrupts).
            if unsafe { core::ptr::read_volatile(p as *const u64) } != PAINT {
                return p;
            }
            p += 8;
        }
        self.top
    }

    /// Deepest stack use seen so far, in bytes.
    pub fn high_water(&self) -> usize {
        self.top - self.lowest_touched()
    }

    /// Stack size in bytes.
    pub const fn size(&self) -> usize {
        self.top - self.bottom
    }

    /// Has anything written into the lowest 4 KiB (the guard)?
    pub fn overflowed(&self) -> bool {
        self.lowest_touched() < self.bottom + GUARD
    }
}
