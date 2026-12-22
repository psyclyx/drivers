//! Tunables.
use crate::chip::{Chip, ChipId, Variant};
use crate::watchdog::Patience;
use core::time::Duration;
use hw::Bound;
use hw::time::{ms, us};

/// Bounds of the waits, and one fixed delay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Time over which `identify` measures the always-on counter.
    pub measure: Duration,
    /// Shader core power, either way.
    pub shader: Bound,
    /// Start of the microcode, and each kernel packet after it.
    pub command: Bound,
    /// An orderly stop, once all submissions are done.
    pub drain: Bound,
    /// Each of the three parts of the bus halt.
    pub halt: Bound,
}

impl Timeouts {
    /// The vendor's: `a6xx_holi_gmu_sptprac_enable()`, `a6xx_rb_start()`,
    /// `ADRENO_IDLE_TIMEOUT` and `a6xx_clear_pending_transactions()`.
    pub const LINUX: Self = Self {
        measure: ms(1),
        shader: Bound::new(ms(10), us(10)),
        command: Bound::new(ms(2000), us(20)),
        drain: Bound::new(ms(20_000), us(20)),
        halt: Bound::new(ms(100), us(100)),
    };
}

/// What a [`Controller`](crate::Controller) is made for.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// The chip's row.
    pub chip: &'static Chip,
    /// Bounds.
    pub timeouts: Timeouts,
    /// For the caller's [`Watchdog`](crate::Watchdog).
    pub patience: Patience,
}

impl Config {
    /// Linux's values for a chip. `None` for a chip this crate does not
    /// drive.
    #[must_use]
    pub fn for_chip(id: ChipId, variant: Variant) -> Option<Self> {
        Some(Self {
            chip: Chip::find(id, variant)?,
            timeouts: Timeouts::LINUX,
            patience: Patience::LINUX,
        })
    }
}
