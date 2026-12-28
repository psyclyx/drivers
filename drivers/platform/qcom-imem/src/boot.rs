//! When the bootloader did what. linux: boot_stats.c.
use crate::{Error, Result, error::fits, regs::STAMP};
use core::num::NonZeroU32;
use hw::Mmio;

/// Two values of the 32-bit sleep counter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Span {
    /// At the start.
    pub start: u32,
    /// At the end.
    pub end: u32,
}
impl Span {
    /// Counter ticks in between, across a wrap.
    pub const fn ticks(self) -> u32 {
        self.end.wrapping_sub(self.start)
    }
    /// The same in microseconds, with the `clock-frequency` of the counter.
    pub const fn micros(self, hz: NonZeroU32) -> u64 {
        self.ticks() as u64 * 1_000_000 / hz.get() as u64
    }
}
/// The record. Its order is start and end of each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// The bootloader.
    pub bootloader: Span,
    /// Loading the kernel.
    pub boot: Span,
    /// Loading the vendor part of the ramdisk.
    pub vendor_boot: Span,
    /// Loading the generic ramdisk.
    pub init_boot: Span,
}
impl Stats {
    /// Read the record. What the bootloader left out is whatever was in the
    /// memory. linux: print_boot_stats.
    pub fn load(m: &impl Mmio, bytes: usize) -> Result<Self> {
        fits(bytes, 32)?;
        let w: [u32; 8] = core::array::from_fn(|i| m.read(STAMP.at(i, 4)));
        // A stamp may be all ones, but the last one was read after them.
        if w[7] == u32::MAX && m.read(STAMP) == u32::MAX {
            return Err(Error::Gone);
        }
        let span = |i: usize| Span {
            start: w[2 * i],
            end: w[2 * i + 1],
        };
        Ok(Self {
            bootloader: span(0),
            boot: span(1),
            vendor_boot: span(2),
            init_boot: span(3),
        })
    }
}
