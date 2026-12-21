//! Battery depletion sensor. Linux bcl_soc.c, bcl_read_soc,
//! bcl_set_soc and bcl_evaluate_soc. The readings and trips are
//! percentages. Never mix them with temperature readings.
use crate::{Invalid, Result};

/// Convert a valid capacity reading to depletion.
#[inline]
pub fn depletion(capacity: u8) -> Result<u8> {
    Ok(100u8
        .checked_sub(capacity)
        .ok_or(Invalid::Percent(capacity))?)
}

/// Independent of the PMIC voltage and current comparators. The
/// owner's battery worker calls [Self::update] at registration and on
/// each successful capacity notification. Missing readings leave the
/// state untouched.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Monitor {
    high: Option<u8>,
    sample: Option<u8>,
}
impl Monitor {
    /// Disabled until the zone owner supplies a high trip.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            high: None,
            sample: None,
        }
    }
    /// Most recent depletion reading in percent.
    #[must_use]
    pub const fn reading(&self) -> Option<u8> {
        self.sample
    }
    /// Currently programmed threshold.
    #[must_use]
    pub const fn trip(&self) -> Option<u8> {
        self.high
    }
    /// Set a high depletion threshold. Pass `None` to disable it.
    /// Returns true if the worker should fetch a fresh capacity now.
    pub fn set_trip(&mut self, high: Option<u8>) -> Result<bool> {
        if let Some(v) = high
            && v > 100
        {
            return Err(Invalid::Percent(v).into());
        }
        let changed = self.high != high;
        self.high = high;
        Ok(changed && high.is_some())
    }
    /// Read and evaluate one capacity notification. Return a trip
    /// for every sample at or above the threshold while enabled.
    #[inline]
    pub fn update(&mut self, capacity: u8) -> Result<Option<u8>> {
        let d = depletion(capacity)?;
        self.sample = Some(d);
        Ok(self.high.filter(|&t| d >= t).map(|_| d))
    }
    /// Invalidate the reading when the supply disappears.
    pub fn invalidate(&mut self) {
        self.sample = None;
    }
}
