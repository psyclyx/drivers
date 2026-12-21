//! Application processor ranges, memory refresh and controller gains.
use crate::{Ect, Error, Result, Words, read::Names};
/// One THERMAL temperature range in degrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// Lower threshold.
    pub lower: u32,
    /// Upper threshold.
    pub upper: u32,
    /// Maximum frequency.
    pub maximum: u32,
    /// Software trip.
    pub trip: u32,
    /// Function flags.
    pub flags: u32,
}

/// Memory temperature response at an MR4 level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mr4 {
    /// Temperature code.
    pub level: u32,
    /// Maximum rate.
    pub maximum: u32,
    /// Minimum rate.
    pub minimum: u32,
    /// Refresh value.
    pub refresh: u32,
    /// Polling interval.
    pub period: u32,
    /// Software trip.
    pub trip: u32,
}

/// PIDTM temperatures and named controller parameters.
#[derive(Clone, Copy, Debug)]
pub struct Pid<'a> {
    /// Temperature thresholds.
    pub temperatures: Words<'a>,
    labels: Names<'a>,
    values: Words<'a>,
}
impl<'a> Pid<'a> {
    /// Iterate named words in firmware order.
    pub fn parameters(self) -> impl Iterator<Item = (&'a str, u32)> + 'a {
        self.labels.iter().zip(self.values.iter())
    }
    /// Exact match on the parameter name.
    pub fn parameter(self, name: &str) -> Result<u32> {
        let mut matches = self.parameters().filter(|(s, _)| *s == name);
        let (_, v) = matches.next().ok_or(Error::Missing)?;
        if matches.next().is_some() {
            return Err(Error::Duplicate);
        }
        Ok(v)
    }
}
impl<'a> Ect<'a> {
    /// AP thermal function.
    pub fn thermal(self, name: &str) -> Result<impl ExactSizeIterator<Item = Range> + 'a> {
        let mut src = self.named("THERMAL", name)?;
        let n = src.count()?;
        Ok(src
            .rows(n)?
            .iter()
            .map(|[lower, upper, maximum, trip, flags]| Range {
                lower,
                upper,
                maximum,
                trip,
                flags,
            }))
    }
    /// Flat MR4 table.
    pub fn mr4(self) -> Result<impl ExactSizeIterator<Item = Mr4> + 'a> {
        let mut b = self.block("MR4")?;
        Ok(b.data
            .rows(b.count)?
            .iter()
            .map(|[level, maximum, minimum, refresh, period, trip]| Mr4 {
                level,
                maximum,
                minimum,
                refresh,
                period,
                trip,
            }))
    }
    /// PIDTM thermal function.
    pub fn pid(self, name: &str) -> Result<Pid<'a>> {
        let mut src = self.named("PIDTM", name)?;
        let n = src.count()?;
        let temperatures = src.words(n)?;
        let count = src.count()?;
        let labels = src.names(count)?;
        let values = src.words(count)?;
        Ok(Pid {
            temperatures,
            labels,
            values,
        })
    }
}
