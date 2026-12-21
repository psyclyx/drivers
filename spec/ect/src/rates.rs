//! DVFS levels and parameters, MINMAX overrides, PLLs and minimum locks.
use crate::{
    Ect, Error, Matrix, Result, Words,
    read::{Names, Rows},
};

/// One DVFS entry, in firmware order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// Frequency in kHz.
    pub khz: u32,
    /// Level enable flag.
    pub enabled: bool,
}

/// Nominal rate limits in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Minimum working frequency.
    pub minimum: u32,
    /// Maximum working frequency.
    pub maximum: u32,
    /// Initial rate, if specified.
    pub boot: Option<u32>,
    /// Wake rate, if specified.
    pub resume: Option<u32>,
}

/// Clock identifier on a DVFS domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Clock<'a> {
    /// Clock name.
    Name(&'a str),
    /// Special function register address.
    Address(u32),
}
#[derive(Clone, Copy, Debug)]
enum Clocks<'a> {
    Names(Names<'a>),
    Addresses(Words<'a>),
}

/// Complete DVFS domain. Column order matches the output of [Domain::clock].
#[derive(Clone, Copy, Debug)]
pub struct Domain<'a> {
    /// Defaults from DVFS or the selected GEN override.
    pub limits: Limits,
    /// Indexed by level, then clock.
    pub values: Matrix<'a>,
    clocks: Clocks<'a>,
    levels: Rows<'a, 2>,
}
impl<'a> Domain<'a> {
    /// Retrieve a clock name or SFR address.
    pub fn clock(self, index: usize) -> Result<Clock<'a>> {
        match self.clocks {
            Clocks::Addresses(words) => words.get(index).map(Clock::Address),
            Clocks::Names(names) => names.iter().nth(index).map(Clock::Name).ok_or(Error::Index),
        }
    }
    /// All operating levels including those masked by firmware.
    pub fn levels(self) -> impl ExactSizeIterator<Item = Level> + DoubleEndedIterator + 'a {
        self.levels.iter().map(|[khz, en]| Level {
            khz,
            enabled: en != 0,
        })
    }
    fn at(self, index: u32) -> Result<Option<u32>> {
        if index == u32::MAX {
            return Ok(None);
        }
        self.levels()
            .nth(index as usize)
            .map(|l| Some(l.khz))
            .ok_or(Error::Index)
    }
    fn matching(self, khz: u32) -> Option<u32> {
        self.levels().find(|l| l.khz == khz).map(|l| l.khz)
    }
}
/// PLL frequency and divider parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ratio {
    /// Rate.
    pub frequency: u32,
    /// Input divider.
    pub p: u32,
    /// Feedback multiplier.
    pub m: u32,
    /// Post divider shift.
    pub s: u32,
    /// Fractional bits.
    pub k: u32,
}

/// PLL table from the calibration image.
#[derive(Clone, Copy, Debug)]
pub struct Pll<'a> {
    /// Hardware PLL type.
    pub kind: u32,
    ratios: Rows<'a, 5>,
}
impl<'a> Pll<'a> {
    /// All supported settings.
    pub fn ratios(self) -> impl ExactSizeIterator<Item = Ratio> + 'a {
        self.ratios.iter().map(|[frequency, p, m, s, k]| Ratio {
            frequency,
            p,
            m,
            s,
            k,
        })
    }
}

/// One minimum rate constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lock {
    /// Parent rate.
    pub main: u32,
    /// Minimum dependent rate.
    pub sub: u32,
}

impl<'a> Ect<'a> {
    /// Decode the domain using the original DVFS defaults.
    pub fn dvfs(self, name: &str) -> Result<Domain<'a>> {
        let block = self.block("DVFS")?;
        let mut src = block.read(name)?;
        let maximum = src.u32()?;
        let minimum = src.u32()?;
        let (boot, resume) = if block.revision >= 2 {
            (src.u32()?, src.u32()?)
        } else {
            (u32::MAX, u32::MAX)
        };
        let mode = if block.revision >= 3 { src.u32()? } else { 1 };
        let n = src.count()?;
        let count = src.count()?;
        let clocks = match mode {
            1 => Clocks::Names(src.names(n)?),
            2 => Clocks::Addresses(src.words(n)?),
            _ => return Err(Error::Mode),
        };
        let levels = src.rows(count)?;
        let values = src.matrix(count, n)?;
        let mut domain = Domain {
            limits: Limits {
                minimum,
                maximum,
                boot: None,
                resume: None,
            },
            levels,
            values,
            clocks,
        };
        domain.limits.boot = domain.at(boot)?;
        domain.limits.resume = domain.at(resume)?;
        Ok(domain)
    }
    /// Apply the MINMAX domain row from GEN, if present. The values
    /// in columns 2 to 5 are MHz. An unavailable row selects row zero.
    /// linux: cal-if/vclk.c.
    pub fn calibrated(self, name: &str, row: usize) -> Result<Domain<'a>> {
        let mut d = self.dvfs(name)?;
        let table = match self.prefixed("MINMAX_", name) {
            Ok(table) => table,
            Err(Error::Missing) => return Ok(d),
            Err(e) => return Err(e),
        };
        let data = table.row(if row < table.rows() { row } else { 0 })?;
        let mhz = |i| data.get(i)?.checked_mul(1000).ok_or(Error::Overflow);
        let minimum = mhz(2)?;
        let maximum = mhz(3)?;
        if minimum > maximum {
            return Err(Error::Value);
        }
        d.limits = Limits {
            minimum,
            maximum,
            boot: d.matching(mhz(4)?),
            resume: d.matching(mhz(5)?),
        };
        Ok(d)
    }
    /// Named PLL parameters.
    pub fn pll(self, name: &str) -> Result<Pll<'a>> {
        let mut src = self.named("PLL", name)?;
        let kind = src.u32()?;
        let n = src.count()?;
        Ok(Pll {
            kind,
            ratios: src.rows(n)?,
        })
    }
    /// MINLOCK constraints.
    pub fn locks(self, name: &str) -> Result<impl ExactSizeIterator<Item = Lock> + 'a> {
        let mut src = self.named("MINLOCK", name)?;
        let n = src.count()?;
        Ok(src.rows(n)?.iter().map(|[main, sub]| Lock { main, sub }))
    }
}
