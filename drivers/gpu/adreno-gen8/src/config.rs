//! Tunables.
use crate::chip::{Chip, Memory};
use crate::watchdog::Patience;
use hw::Bound;
use hw::time::{ms, us};

/// Bounds of the waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Each register handshake with the GMU and the resource controller.
    pub gmu: Bound,
    /// The answer to a message.
    pub message: Bound,
    /// Votes on their way to the rails.
    pub votes: Bound,
    /// Each kernel packet of the ladder, and an orderly stop.
    pub command: Bound,
    /// Clock gating settings on their way to the slices.
    pub gating: Bound,
    /// A write pointer that the GMU's fence dropped.
    pub doorbell: Bound,
    /// Each part of the bus halt.
    pub halt: Bound,
}

impl Timeouts {
    /// The vendor's: `gmu_core_timed_poll_check(.., 100, ..)`,
    /// `HFI_RSP_TIMEOUT`, `gen8_complete_rpmh_votes(gmu, 2)`,
    /// `adreno_spin_idle(.., 2000)`, `gen8_hwcg_set()` (with upstream's
    /// 10 us), `gen8_fenced_write()` and `_do_gbif_halt()`.
    pub const LINUX: Self = Self {
        gmu: Bound::new(ms(100), us(100)),
        message: Bound::new(ms(1000), us(50)),
        votes: Bound::new(ms(2), us(100)),
        command: Bound::new(ms(2000), us(20)),
        gating: Bound::new(us(10), us(1)),
        doorbell: Bound::new(ms(2), us(10)),
        halt: Bound::new(ms(100), us(100)),
    };
}

/// What the GMU firmware is asked to do by itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Features {
    /// Collapse the core between frames after this many always-on ticks
    /// (`HFI_FEATURE_IFPC`).
    pub collapse: Option<u16>,
    /// Drop the bus vote as well, once collapsed (`HFI_FEATURE_MINBW`).
    /// Without effect if `collapse` is `None`.
    pub min_bandwidth: bool,
    /// Limit the current drawn from the battery (`HFI_FEATURE_BCL`).
    /// Switched on only if the secure world has set its half.
    pub battery_limit: bool,
    /// Limit the current per rail (`HFI_FEATURE_CLX`,
    /// `HFI_FEATURE_IFF_PCLX`). Switched on only if the secure world has set
    /// its half.
    pub current_limit: bool,
    /// Stretch clocks when the voltage dips (`HFI_FEATURE_ACD`), for levels
    /// that have a value. The always-on processor has to be told first: the
    /// README has the message.
    pub adaptive_clock: bool,
}

impl Features {
    /// The vendor's (`gen8_gmu_probe()`), except that adaptive clocking
    /// needs the caller's help and is off.
    pub const LINUX: Self = Self {
        collapse: Some(0x1680),
        min_bandwidth: true,
        battery_limit: true,
        current_limit: true,
        adaptive_clock: false,
    };
}

/// How the firmware schedules. Counts only for a
/// [`Scheduler`](crate::Scheduler).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scheduling {
    /// Have it watch for streams that run too long
    /// (`HFI_FEATURE_BAIL_OUT_TIMER`).
    pub long_streams: bool,
    /// Let urgent work interrupt other work.
    pub preemption: Option<Preemption>,
}

impl Scheduling {
    /// The vendor's.
    pub const LINUX: Self = Self {
        long_streams: true,
        preemption: Some(Preemption::LINUX),
    };
}

/// How work is interrupted (`enable_preemption()`): by the firmware, or by
/// [`Rings`](crate::Rings).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Preemption {
    /// Where: 0 between submissions, 1 also between bins, 2 also between
    /// draws.
    pub level: u8,
    /// Save on-chip memory at level 1 (`usesgmem`).
    pub save_gmem: bool,
    /// Skip saving where a context says that it may be left out
    /// (`skipsaverestore`).
    pub skip_save: bool,
    /// How long an interruption may take before the GPU counts as hung
    /// (`ADRENO_PREEMPT_TIMEOUT`).
    pub timeout_ms: u32,
}

impl Preemption {
    /// The vendor's for this chip.
    pub const LINUX: Self = Self {
        level: 1,
        save_gmem: true,
        skip_save: true,
        timeout_ms: 10_000,
    };
    pub(crate) const fn data(self) -> u32 {
        (self.level as u32 & 3) | (self.save_gmem as u32) << 2 | (self.skip_save as u32) << 3
    }
}

/// What a [`Controller`](crate::Controller) is made for.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// The chip's row.
    pub chip: &'static Chip,
    /// The board's memory.
    pub memory: Memory,
    /// What the GMU does by itself.
    pub features: Features,
    /// How it schedules.
    pub scheduling: Scheduling,
    /// System cache slice of the GPU, if the caller has activated one
    /// (`_llc_configure_gpu_scid()`).
    pub cache_slice: Option<u8>,
    /// Bounds.
    pub timeouts: Timeouts,
    /// For the caller's [`Watchdog`](crate::Watchdog).
    pub patience: Patience,
}

impl Config {
    /// Linux's values for a chip id. `None` for a chip this crate does not
    /// drive.
    #[must_use]
    pub fn for_chip(id: u32) -> Option<Self> {
        let chip = Chip::find(id)?;
        Some(Self {
            chip,
            memory: Memory::for_chip(chip),
            features: Features::LINUX,
            scheduling: Scheduling::LINUX,
            cache_slice: None,
            timeouts: Timeouts::LINUX,
            patience: Patience::LINUX,
        })
    }
}
