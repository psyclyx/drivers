//! CPU lockup monitoring from the GS hardlockup-watchdog driver.
//!
//! One monitor tracks all participating pinned timers. The caller passes
//! completed timer callbacks and handles any escalation. This detector
//! never refreshes the S3C2410 watchdog.
use crate::{Invalid, Result};
use core::time::Duration;
use hw::time::Instant;

/// Effective policy after the host applies its panic setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Pinned timer period in seconds.
    pub sample_seconds: u32,
    /// Number of timer callbacks per check.
    pub opportunities: u32,
    /// Request a host panic on the first warning.
    pub panic: bool,
}

/// One CPU has failed to advance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alert {
    /// Stalled logical CPU.
    pub cpu: u8,
    /// Host policy requests a panic.
    pub panic: bool,
    /// Last accepted heartbeat or activation.
    pub last: Instant,
}

#[derive(Clone, Copy, Default)]
struct Counter {
    touched: Instant,
    tick: u64,
    seen: u64,
    warned: bool,
}

/// Find the next online CPU in cyclic order. A lone CPU cannot observe itself.
/// Linux watchdog_next_cpu.
#[inline]
pub const fn peer(allowed: u64, cpu: u8) -> Option<u8> {
    if cpu >= 64 || allowed & (1 << cpu) == 0 {
        return None;
    }
    let others = allowed & !(1u64 << cpu);
    if others == 0 {
        return None;
    }
    let later = others & (u64::MAX << cpu);
    Some(if later != 0 {
        later.trailing_zeros() as u8
    } else {
        others.trailing_zeros() as u8
    })
}

// Linux get_timestamp divides by 2^30, deliberately distinct from the
// pinned timer's period in decimal seconds.
#[inline]
pub(crate) const fn expired(now: Instant, touched: Instant, threshold: u32) -> bool {
    let now = now.as_nanos() >> 30;
    let last = touched.as_nanos() >> 30;
    now > last && now - last >= threshold as u64
}

/// CPU-local progress, owned and serialized by the caller.
pub struct Monitor<const N: usize> {
    cfg: Policy,
    threshold: u32,
    allowed: u64,
    cpu: [Counter; N],
}
impl<const N: usize> Monitor<N> {
    /// Construct an inactive monitor. Reject zero periods and counter overflow.
    pub fn new(cfg: Policy) -> Result<Self> {
        if N == 0 || N > 64 {
            return Err(Invalid::Cpu.into());
        }
        let threshold = cfg
            .sample_seconds
            .checked_mul(cfg.opportunities)
            .filter(|&n| n != 0)
            .ok_or(Invalid::Timing)?;
        Ok(Self {
            cfg,
            threshold,
            allowed: 0,
            cpu: [Counter::default(); N],
        })
    }
    /// Period for each pinned timer.
    pub const fn period(&self) -> Duration {
        Duration::from_secs(self.cfg.sample_seconds as u64)
    }
    /// Bitmask of active timers.
    pub const fn allowed(&self) -> u64 {
        self.allowed
    }
    /// Start a new timer after CPU bring-up or resuming from suspend.
    /// Existing timers retain their progress.
    pub fn online(&mut self, cpu: u8, now: Instant) -> Result<()> {
        let slot = self.cpu.get_mut(usize::from(cpu)).ok_or(Invalid::Cpu)?;
        if self.allowed & (1 << cpu) == 0 {
            slot.touched = now;
            self.allowed |= 1 << cpu;
        }
        Ok(())
    }
    /// Cancel the pinned timer and drain pending callbacks before offlining.
    pub fn offline(&mut self, cpu: u8) -> Result<()> {
        if usize::from(cpu) >= N {
            return Err(Invalid::Cpu.into());
        }
        self.allowed &= !(1 << cpu);
        Ok(())
    }
    /// Record a timer callback and, on the configured cadence, sample the
    /// successor's progress. Emit a single alert per uninterrupted stall.
    /// Linux hardlockup_watchdog_fn and watchdog_check_hardlockup_other_cpu.
    #[inline]
    pub fn tick(&mut self, cpu: u8, now: Instant) -> Result<Option<Alert>> {
        if usize::from(cpu) >= N || self.allowed & (1 << cpu) == 0 {
            return Err(Invalid::Cpu.into());
        }
        let local = &mut self.cpu[usize::from(cpu)];
        if now < local.touched {
            return Err(Invalid::Timing.into());
        }
        local.tick = local.tick.wrapping_add(1);
        local.touched = now;
        if !local.tick.is_multiple_of(u64::from(self.cfg.opportunities)) {
            return Ok(None);
        }
        let Some(next) = peer(self.allowed, cpu) else {
            return Ok(None);
        };
        let other = &mut self.cpu[usize::from(next)];
        let stalled = other.tick == other.seen && expired(now, other.touched, self.threshold);
        other.seen = other.tick;
        let alert = (stalled && !other.warned).then_some(Alert {
            cpu: next,
            panic: self.cfg.panic,
            last: other.touched,
        });
        other.warned = stalled;
        Ok(alert)
    }
}
