//! Immutable hardware integration policy.
//! linux: g2d_drv.c device data, g2d_task.h and g2d_regs.h.
use crate::{Invalid, Result, Throughput};
use hw::{
    Bound,
    time::{ms, us},
};

/// Source register layout and capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// Four sources. Lossless SBWC and AFBC v1.2.
    Gs101,
    /// Adds lossy SBWC.
    Gs201,
    /// Moves sources up one bank and adds a solid background layer.
    Zuma,
}
impl Family {
    /// Maximum source count including solid color.
    #[inline]
    pub const fn layers(self) -> usize {
        if matches!(self, Self::Zuma) { 5 } else { 4 }
    }
    /// First layer update position relative to bank zero.
    #[inline]
    pub const fn first(self) -> usize {
        if matches!(self, Self::Zuma) { 1 } else { 0 }
    }
    /// Source register base for a zero-based software index.
    #[inline]
    pub const fn source(self, index: usize) -> Option<u32> {
        if index >= self.layers() {
            None
        } else {
            Some(((index + self.first() + 2) as u32) << 8)
        }
    }
}

/// Bounded polling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Handoff or drain.
    pub idle: Bound,
    /// FIFO idle after global reset.
    pub reset: Bound,
    /// Wait for any in-flight job to complete.
    pub frame: Bound,
}
impl Timeouts {
    /// Linux has a 500 ms job timer and 120 status reads on reset.
    /// Space reset reads by one microsecond.
    pub const LINUX: Self = Self {
        idle: Bound::new(ms(500), us(100)),
        reset: Bound::new(us(120), us(1)),
        frame: Bound::new(ms(500), us(100)),
    };
}

/// Integration contract for a single job manager.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Source addressing and feature profile.
    pub family: Family,
    /// Optional expected VERSION_INFO, checked before reset.
    pub revision: Option<u32>,
    /// Require an idle engine at handoff before resetting it.
    pub drain: bool,
    /// Bounded polling.
    pub timeouts: Timeouts,
    /// Scaler throughput used for performance votes.
    pub throughput: Throughput,
}
impl Config {
    /// Use the Linux fallback throughput and drain pending work on handoff.
    pub const fn new(family: Family) -> Self {
        Self {
            family,
            revision: None,
            drain: true,
            timeouts: Timeouts::LINUX,
            throughput: Throughput::LINUX,
        }
    }
    pub(crate) fn validate(&self) -> Result<()> {
        if self.revision == Some(u32::MAX)
            || !self.throughput.valid()
            || [self.timeouts.idle, self.timeouts.reset, self.timeouts.frame]
                .iter()
                .any(|b| b.poll.is_zero() && !b.limit.is_zero())
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
}
