//! One interrupt block: raw status, clear, mask, status.

use core::time::Duration;
use hw::time::Instant;

/// The GPU's interrupt lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    /// Firmware interface. Vector 0 of the model.
    Job,
    /// Page faults. Vector 1.
    Mmu,
    /// Everything else. Vector 2.
    Gpu,
}

#[derive(Default)]
pub(crate) struct Block {
    pub(crate) raw: u32,
    pub(crate) mask: u32,
    /// Interrupts to lose.
    pub(crate) lose: u32,
    /// Collect interrupts for this long before showing them.
    pub(crate) delay: Duration,
    held: u32,
    release: Option<Instant>,
}

impl Block {
    pub(crate) fn raise(&mut self, now: Instant, bits: u32) {
        if self.lose > 0 {
            self.lose -= 1;
        } else if self.delay.is_zero() {
            self.raw |= bits;
        } else {
            self.held |= bits;
            self.release.get_or_insert(now + self.delay);
        }
    }

    pub(crate) fn asserted(&self) -> bool {
        self.raw & self.mask != 0
    }

    pub(crate) fn tick(&mut self, now: Instant) -> Option<Instant> {
        if self.release.is_some_and(|at| at <= now) {
            self.release = None;
            self.raw |= core::mem::take(&mut self.held);
        }
        self.release
    }

    /// Registers at 0 `RAWSTAT`, 4 `CLEAR`, 8 `MASK`, 12 `STATUS`.
    pub(crate) fn read(&self, at: usize) -> u32 {
        match at {
            0 => self.raw,
            8 => self.mask,
            12 => self.raw & self.mask,
            _ => 0,
        }
    }

    pub(crate) fn write(&mut self, at: usize, v: u32) {
        match at {
            0 => self.raw |= v,
            4 => self.raw &= !v,
            8 => self.mask = v,
            _ => {}
        }
    }

    /// A reset forgets what is pending, and the mask unless `keep_mask`.
    pub(crate) fn reset(&mut self, keep_mask: bool) {
        (self.raw, self.held, self.release) = (0, 0, None);
        if !keep_mask {
            self.mask = 0;
        }
    }
}
