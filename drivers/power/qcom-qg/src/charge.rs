//! Optional open-circuit interpolation and integer coulomb accounting.
//! Battery identification, profile choice and smoothing are host policy.
use crate::{Batch, Error, Invalid, Result};

/// An open-circuit voltage curve at a caller-selected temperature.
/// Points are ascending microvolts and nondecreasing basis points.
#[derive(Clone, Copy, Debug)]
pub struct Curve<'a>(&'a [(u32, u16)]);
impl<'a> Curve<'a> {
    /// Validate the profile once.
    pub fn new(points: &'a [(u32, u16)]) -> Result<Self> {
        if points.len() < 2
            || points
                .windows(2)
                .any(|w| w[0].0 >= w[1].0 || w[0].1 > w[1].1 || w[1].1 > 10_000)
        {
            return Err(Error::Invalid(Invalid::Curve));
        }
        Ok(Self(points))
    }
    /// Interpolate in basis points, saturating at the first and last
    /// measured points. Use a rested cell or a qualified OCV sample.
    pub fn soc(self, uv: u32) -> u16 {
        let i = self.0.partition_point(|p| p.0 <= uv);
        if i == 0 {
            return self.0[0].1;
        }
        let (low, start) = self.0[i - 1];
        if i == self.0.len() {
            return start;
        }
        let (high, end) = self.0[i];
        start + (u64::from(end - start) * u64::from(uv - low) / u64::from(high - low)) as u16
    }
}
/// Accumulator retaining fractional microamp hours between FIFO updates.
#[derive(Debug, Clone, Copy)]
pub struct Charge {
    full: i64,
    remaining: i64,
}
impl Charge {
    /// Seed from a qualified estimate, basis points of full capacity.
    pub fn new(full_uah: u32, soc: u16) -> Result<Self> {
        if full_uah == 0 {
            return Err(Error::Invalid(Invalid::Capacity));
        }
        if soc > 10_000 {
            return Err(Error::Invalid(Invalid::Soc));
        }
        let full = i64::from(full_uah) * 3_600_000;
        Ok(Self {
            full,
            remaining: full / 10_000 * i64::from(soc),
        })
    }
    /// Combine a recent sample and external temperature with this
    /// state of charge. Convert QG positive discharge current into
    /// positive charge current, including the minimum signed value.
    pub const fn pack(self, sample: crate::Sample, temperature_mc: i32) -> Option<charger::Pack> {
        charger::Pack::new(
            sample.voltage_uv,
            -(sample.current_ua as i64),
            temperature_mc,
            self.soc(),
        )
    }
    /// Consume a non-overlapping batch exactly once.
    pub fn apply(&mut self, batch: &Batch) {
        self.remaining = self
            .remaining
            .saturating_sub(batch.discharge())
            .clamp(0, self.full);
    }
    /// Remaining microamp hours.
    pub const fn remaining_uah(self) -> u32 {
        (self.remaining.unsigned_abs() / 3_600_000) as u32
    }
    /// Remaining basis points.
    pub const fn soc(self) -> u16 {
        (self.remaining.unsigned_abs() / (self.full.unsigned_abs() / 10_000)) as u16
    }
}
