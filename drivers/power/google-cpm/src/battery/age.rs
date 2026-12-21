//! Optional age-adjusted charge rate (AACR).
//!
//! linux: gbms_aacr_fade10, aacr_get_reference_capacity and
//! aacr_get_capacity_for_algo. The host selects the policy and supplies
//! trusted cycle and capacity measurements for the same battery.
use crate::{Invalid, Result};

/// A reference point on the pack's capacity loss curve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fade {
    /// Equivalent full cycles.
    pub cycles: u32,
    /// Fraction of design capacity lost, in thousandths.
    pub loss: u16,
}

/// How to combine a learned full capacity with the reference curve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Use the reference alone.
    Reference,
    /// Use at least the reference capacity.
    LowerBound,
    /// Use at most the reference capacity before the minimum clamp.
    UpperBound,
}

/// Charge table capacity policy. Use the returned mAh value in
/// [`MultiStep::new`](super::MultiStep::new) at the start of a session.
#[derive(Debug, Clone, Copy)]
pub struct Aging<'a> {
    /// Last cycle with no adjustment.
    pub grace: u32,
    /// First cycle forced to the end-of-life capacity.
    pub end: Option<u32>,
    /// Minimum percentage before rounding when using a learned capacity.
    pub minimum: u8,
    /// Percentage from the end cycle onwards.
    pub cliff: u8,
    /// Capacity selection algorithm.
    pub method: Method,
    /// Optional monotone curve. Without one, use a linear 20% fade
    /// between the grace period and the configured end cycle.
    pub curve: &'a [Fade],
}

impl Aging<'_> {
    /// linux: batt_init_aacr_profile defaults. Pack support and opt-in
    /// are the caller's responsibility.
    pub const LINUX: Self = Self {
        grace: 400,
        end: None,
        minimum: 80,
        cliff: 50,
        method: Method::LowerBound,
        curve: &[],
    };
    fn valid(self) -> bool {
        (1..=100).contains(&self.minimum)
            && (1..=100).contains(&self.cliff)
            && self.end.is_none_or(|n| n > self.grace)
            && self
                .curve
                .first()
                .is_none_or(|p| p.cycles > 0 || (p.loss == 0 && self.curve.len() > 1))
            && self.curve.last().is_none_or(|p| p.loss < 1000)
            && self
                .curve
                .windows(2)
                .all(|p| p[0].cycles < p[1].cycles && p[0].loss <= p[1].loss)
    }

    fn fade(self, cycles: u32) -> u64 {
        if self.curve.is_empty() {
            return self.end.map_or(0, |end| {
                200 * u64::from(cycles - self.grace) / u64::from(end - self.grace)
            });
        }
        // Extend the last segment if the gauge is beyond the table.
        let i = self
            .curve
            .partition_point(|p| cycles >= p.cycles)
            .min(self.curve.len() - 1);
        let a = if i == 0 {
            Fade { cycles: 0, loss: 0 }
        } else {
            self.curve[i - 1]
        };
        let b = self.curve[i];
        u64::from(a.loss)
            + u64::from(cycles - a.cycles) * u64::from(b.loss - a.loss)
                / u64::from(b.cycles - a.cycles)
    }

    /// Select effective capacity in mAh. Missing learned data is an
    /// error only when the selected region and algorithm require it.
    /// Reject an exhausted curve instead of restoring design current.
    pub fn capacity(self, design_mah: u16, cycles: u32, full_uah: Option<u32>) -> Result<u16> {
        if design_mah == 0 || !self.valid() {
            return Err(Invalid::Profile.into());
        }
        if cycles <= self.grace {
            return Ok(design_mah);
        }
        let design = u32::from(design_mah);
        let value = if self.end.is_some_and(|c| cycles >= c) {
            design * u32::from(self.cliff) / 100
        } else {
            let loss = self.fade(cycles);
            if loss >= 1000 {
                return Err(Invalid::Profile.into());
            }
            let reference = design - design * (loss as u32) / 1000;
            if self.method == Method::Reference {
                return Ok(reference as u16);
            }
            let full = full_uah.filter(|v| *v >= 1000).ok_or(Invalid::Request)? / 1000;
            let capped = full.min(design);
            let adjusted = if self.method == Method::UpperBound {
                capped.min(reference)
            } else {
                capped.max(reference)
            };
            adjusted.max(design * u32::from(self.minimum) / 100) / 50 * 50
        };
        if value == 0 {
            return Err(Invalid::Profile.into());
        }
        Ok(value as u16)
    }
}
