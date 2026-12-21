//! Permitted CPU and device rates in firmware order.
//!
//! Linux exynos-acme.c, gs-devfreq.c, cal-if/vclk.c. ECT supplies the
//! frequency keys and the boot and resume defaults. The live ACPM map
//! supplies bin-specific voltages. Preserve the offset of the first
//! usable level when translating TMU cooling indices.
use crate::{Domain, Fault, Invalid, Point, Result};

/// Physical operating limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Lowest permitted frequency in kHz.
    pub minimum: u32,
    /// Highest permitted frequency in kHz.
    pub maximum: u32,
    /// Optional maximum operating voltage in microvolts.
    pub max_uv: Option<u32>,
}

impl Limits {
    /// No further restrictions on the firmware table.
    pub const OPEN: Self = Self {
        minimum: 0,
        maximum: u32::MAX,
        max_uv: None,
    };
    fn permits(self, p: Point) -> bool {
        (self.minimum..=self.maximum).contains(&p.khz) && self.max_uv.is_none_or(|uv| p.uv <= uv)
    }
}
/// A nonempty contiguous window into one firmware table. The public
/// cooling index counts down from the highest rate, even if firmware
/// stores its rates in ascending order.
#[derive(Debug, Clone, Copy)]
pub struct Table<'a> {
    domain: Domain<'a>,
    descending: bool,
    first: u8,
    count: u8,
    offset: u8,
    boot: Option<u32>,
    resume: Option<u32>,
}
impl<'a> Table<'a> {
    /// Select a contiguous range and reject inverted or repeated rates.
    pub fn new(domain: Domain<'a>, limits: Limits) -> Result<Self> {
        let points = domain.points();
        let descending = points.len() < 2 || domain.level(0)?.khz > domain.level(1)?.khz;
        let mut first = None;
        let mut count = 0;
        let mut prev = None;
        for (n, p) in points.enumerate() {
            if prev.is_some_and(|f| if descending { f <= p.khz } else { f >= p.khz }) {
                return Err(Invalid::Table.into());
            }
            prev = Some(p.khz);
            if limits.permits(p) {
                let start = *first.get_or_insert(n);
                if n != start + count {
                    return Err(Invalid::Table.into());
                }
                count += 1;
            }
        }
        let first = first.ok_or(Invalid::Frequency)? as u8;
        let count = count as u8;
        let offset = if descending {
            first
        } else {
            domain.layout().levels - (first + count)
        };
        Ok(Self {
            domain,
            descending,
            first,
            count,
            offset,
            boot: domain.initial().map(|p| p.khz),
            resume: None,
        })
    }
    /// Apply the selected GEN MINMAX row and validate the resulting
    /// descending ECT keys against the live FVMAP range. Retain ECT's
    /// original indices for firmware thermal reports.
    pub fn calibrated(
        domain: Domain<'a>,
        mut limits: Limits,
        ect: ect::Ect<'_>,
        name: &str,
        row: usize,
    ) -> Result<Self> {
        let d = ect.calibrated(name, row).map_err(Fault::Calibration)?;
        limits.minimum = limits.minimum.max(d.limits.minimum);
        limits.maximum = limits.maximum.min(d.limits.maximum);
        let mut t = Self::new(domain, limits)?;
        let high = t.highest().khz;
        let mut keys = d.levels().map(|l| l.khz).peekable();
        let mut offset = 0u8;
        let mut previous = u32::MAX;
        while let Some(&f) = keys.peek() {
            if f <= high {
                break;
            }
            if f >= previous {
                return Err(Invalid::Table.into());
            }
            previous = f;
            offset = offset.checked_add(1).ok_or(Invalid::Table)?;
            keys.next();
        }
        if t.points().any(|p| keys.next() != Some(p.khz))
            || keys.next().is_some_and(|f| f >= t.lowest().khz)
        {
            return Err(Invalid::Table.into());
        }
        t.offset = offset;
        t.boot = d.limits.boot.or(t.boot);
        t.resume = d.limits.resume;
        Ok(t)
    }
    /// Backing firmware domain.
    pub const fn domain(&self) -> Domain<'a> {
        self.domain
    }
    /// Number of valid levels.
    pub const fn count(&self) -> u8 {
        self.count
    }
    /// Full-table rows above the highest permitted frequency.
    pub const fn offset(&self) -> u8 {
        self.offset
    }
    fn at(&self, descending: u8) -> Point {
        let i = if self.descending {
            descending
        } else {
            self.count - 1 - descending
        };
        self.domain.point(self.first + i)
    }
    /// All points from highest to lowest.
    pub fn points(&self) -> impl ExactSizeIterator<Item = Point> + DoubleEndedIterator + '_ {
        (0..self.count).map(|index| self.at(index))
    }
    /// Highest supported rate.
    pub fn highest(&self) -> Point {
        self.at(0)
    }
    /// Lowest supported rate.
    pub fn lowest(&self) -> Point {
        self.at(self.count - 1)
    }
    /// Descending cooling device index.
    pub fn cooling(&self, index: u8) -> Result<Point> {
        if index >= self.count {
            return Err(Invalid::Level.into());
        }
        Ok(self.at(index))
    }
    /// Ascending CPU frequency index.
    pub fn cpu(&self, index: u8) -> Result<Point> {
        if index >= self.count {
            return Err(Invalid::Level.into());
        }
        Ok(self.at(self.count - 1 - index))
    }
    /// Convert a full ECT index to the local cooling index, clamping
    /// at either end. Linux get_freq_table_index.
    pub fn cooling_index(&self, ect: u32) -> u8 {
        index(ect, self.offset, self.count)
    }
    /// Rate cap from one junction thermal state.
    pub fn junction(&self, ect: u32) -> Point {
        self.at(self.cooling_index(ect))
    }
    /// Lowest supported point at or above a rate. Saturate to the highest.
    pub fn up(&self, khz: u32) -> Point {
        self.points()
            .rev()
            .find(|p| p.khz >= khz)
            .unwrap_or_else(|| self.highest())
    }
    /// Highest supported point at or below a rate. Saturate to the lowest.
    pub fn down(&self, khz: u32) -> Point {
        self.points()
            .find(|p| p.khz <= khz)
            .unwrap_or_else(|| self.lowest())
    }
    /// Clamp a request to the operating points that satisfy the cap.
    /// A conflicting minimum yields to the cap.
    pub fn resolve(&self, target: u32, minimum: u32, maximum: u32) -> Point {
        let upper = self.down(maximum);
        if target.max(minimum) >= upper.khz {
            upper
        } else {
            self.up(target.max(minimum))
        }
    }
    /// Boot fallback for a running rate outside the calibrated range.
    pub fn boot(&self) -> Point {
        self.boot.map_or_else(|| self.highest(), |f| self.up(f))
    }
    /// Rate used during suspend, with an optional platform override.
    pub fn resume(&self, khz: Option<u32>) -> Point {
        khz.or(self.resume)
            .map_or_else(|| self.lowest(), |f| self.up(f))
    }
}

pub(crate) fn index(ect: u32, offset: u8, count: u8) -> u8 {
    ect.saturating_sub(u32::from(offset))
        .min(u32::from(count.saturating_sub(1))) as u8
}
