//! Which groups run, and getting them on and off their slots.
//!
//! The firmware has a few group slots and runs whatever is on them. This
//! module decides who that is (`plan`, a pure function) and carries the
//! decision out in two rounds: first groups leave and priorities change,
//! then, once the firmware has confirmed that, others take their place. A
//! slot is never asked for two things at once.
//!
//! # Dropped futures
//!
//! Every request is noted in its `OnSlot` before the firmware is told,
//! and stays there until the answer has been acted on. So a call that finds
//! requests from a dropped one waits for those first.
//!
//! linux: `panthor_sched.c`; kbase `mali_kbase_csf_scheduler.c`

mod group;
pub(crate) mod plan;
mod run;
mod wait;
pub use group::{Endpoints, Group, Groups, Handle, Phase, Queue, Report};
pub use plan::Class;
pub use run::{OutOfMemory, Seen, Tick};
pub use wait::{Condition, SyncWait};

use crate::config::Config;
use crate::slots::Slot;
use hw::Instant;

/// A group on a slot.
#[derive(Debug, Clone, Copy)]
struct OnSlot {
    /// Its index in the caller's table.
    group: usize,
    space: Slot,
    priority: u8,
    /// Bits of `CSG_REQ` that the firmware has yet to acknowledge.
    asked: u32,
}

/// The slot table and the clocks.
#[derive(Debug)]
pub(crate) struct Scheduler<const N: usize> {
    slots: [Option<OnSlot>; N],
    /// The next unused place in line.
    next_turn: u64,
    /// What the firmware said and the caller has not been told.
    pub(crate) seen: Seen,
    /// When groups take turns.
    rotate_at: Instant,
    /// When to see whether the firmware is alive.
    ping_at: Instant,
    /// When to look again at jobs whose end is not confirmed.
    look_at: Option<Instant>,
}

impl<const N: usize> Scheduler<N> {
    pub(crate) const fn new() -> Self {
        Self {
            slots: [None; N],
            next_turn: 1,
            seen: Seen::NOTHING,
            rotate_at: Instant::ZERO,
            ping_at: Instant::ZERO,
            look_at: None,
        }
    }
    pub(crate) fn restarted(&mut self, now: Instant, cfg: &Config) {
        self.rotate_at = now;
        self.ping_at = now.saturating_add(cfg.ping);
    }
    pub(crate) fn look_again(&mut self, at: Instant) {
        self.look_at = Some(self.look_at.map_or(at, |old| old.min(at)));
    }
    fn turn(&mut self) -> u64 {
        self.next_turn += 1;
        self.next_turn - 1
    }
}
