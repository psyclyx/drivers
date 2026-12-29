//! # halos-qcom-gclk
//!
//! The cycle counter of a CPU cluster of the SM8850 (`qcom,gclk`). The
//! scheduler takes the speed at which a task ran from it. linux: vendor
//! kernel/sched/walt/walt_gclk_cycle_counter_driver.c.
//!
//! ## Layers
//!
//! [`Counter`] reads the register. [`Sample`] turns two readings into
//! cycles and a frequency, without I/O.
//!
//! ## Who owns what
//!
//! Firmware runs the counter. The driver only reads it. The caller maps one
//! window for each cluster, in the order of the cluster numbers.
//!
//! ## Concurrency contract
//!
//! A counter has no state, so any CPU may read it at any time, also in the
//! scheduler and in interrupts. Nothing waits.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Counter::new` | walt_gclk_cycle_counter_driver_probe |
//! | run | `cycles`, `sample` | walt_get_ncc_gclk_cycle_counter |
//!
//! There is nothing to start, stop or recover.
//!
//! ## Wiring it into a kernel
//!
//! Keep a [`Sample`] for each task and compare it with a new one when the
//! task leaves its CPU. `Mmio::read64` must be one access of 64 bits: two
//! halves can belong to different counts.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
use hw::{Clock, Instant, Mmio};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gclk";
hw::errors! {}
hw::regs! {
    /// One cluster.
    pub map CLUSTER {
        /// Cycles so far.
        CYCLES: u64 = 0x0, unordered;
    }
}

/// The counter of one cluster.
#[derive(Clone, Copy, Debug)]
pub struct Counter<M> {
    m: M,
}
impl<M: Mmio> Counter<M> {
    /// Bind the eight bytes of a cluster. No access.
    pub const fn new(m: M) -> Self {
        Self { m }
    }
    /// Cycles of the cluster so far. Linux adds up differences, which
    /// gives the same number.
    #[inline]
    pub fn cycles(&self) -> Result<u64> {
        match self.m.read(CYCLES) {
            u64::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// The cycles with the time of the reading.
    #[inline]
    pub fn sample<C: Clock + ?Sized>(&self, clock: &C) -> Result<Sample> {
        Ok(Sample {
            cycles: self.cycles()?,
            at: clock.now(),
        })
    }
}
/// One reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Cycles so far.
    pub cycles: u64,
    /// When.
    pub at: Instant,
}
impl Sample {
    /// Cycles since an earlier reading. `None` if the counter fell. It
    /// takes a century to wrap, so then it started again, and the next pair
    /// of readings is good. Linux counts a wrap instead, which gives a
    /// number close to 2^64.
    #[inline]
    #[must_use]
    pub const fn cycles_since(&self, earlier: &Self) -> Option<u64> {
        self.cycles.checked_sub(earlier.cycles)
    }
    /// Mean clock in kHz since an earlier reading, or `None` also if no
    /// time passed. linux: `update_task_rq_cpu_cycles` in walt.c.
    #[inline]
    #[must_use]
    pub fn khz_since(&self, earlier: &Self) -> Option<u64> {
        let cycles = u128::from(self.cycles_since(earlier)?) * 1_000_000;
        let ns = self.at.since(earlier.at).as_nanos();
        u64::try_from(cycles.checked_div(ns)?).ok()
    }
}
