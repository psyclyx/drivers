//! Process binning, PMIC voltage steps, margins and RCC values.
//! Linux cal-if/fvmap_asv.c.
use crate::{
    Ect, Error, Result, Words,
    read::{Read, span},
};

/// PMIC voltage step used by packed ASV and MARGIN in microvolts.
pub const STEP_UV: u32 = 6250;

#[derive(Clone, Copy, Debug)]
enum Data<'a> {
    Words(Words<'a>),
    Bytes(&'a [u8]),
}
#[derive(Clone, Copy, Debug)]
struct Grid<'a> {
    rows: usize,
    cols: usize,
    data: Data<'a>,
}
impl<'a> Grid<'a> {
    fn new(mut src: Read<'a>, rows: usize, cols: usize, packed: bool) -> Result<Self> {
        let n = span(rows, cols)?;
        let data = if packed {
            Data::Bytes(src.take(n)?)
        } else {
            Data::Words(src.words(n)?)
        };
        Ok(Self { rows, cols, data })
    }
    fn value(self, level: usize, group: usize, step: u32) -> Result<u32> {
        if level >= self.rows || group >= self.cols {
            return Err(Error::Index);
        }
        let index = level * self.cols + group;
        match self.data {
            Data::Bytes(bytes) => u32::from(bytes[index])
                .checked_mul(step)
                .ok_or(Error::Overflow),
            Data::Words(words) => words.get(index),
        }
    }
}

/// Voltage correction in a MARGIN domain.
#[derive(Clone, Copy, Debug)]
pub struct Trim<'a>(Grid<'a>);
impl Trim<'_> {
    /// Positive voltage offset in microvolts.
    pub fn uv(self, level: usize, group: usize) -> Result<u32> {
        self.0.value(level, group, STEP_UV)
    }
}

/// An adaptive supply voltage table.
#[derive(Clone, Copy, Debug)]
pub struct Voltage<'a> {
    /// Manufacturing version identifier.
    pub version: u32,
    /// Boot index, if specified.
    pub boot: Option<usize>,
    /// Resume index, if specified.
    pub resume: Option<usize>,
    enabled: Option<Words<'a>>,
    grid: Grid<'a>,
}
impl Voltage<'_> {
    /// The original format has no per-level enable bits.
    pub fn enabled(self, level: usize) -> Result<bool> {
        if level >= self.grid.rows {
            return Err(Error::Index);
        }
        self.enabled
            .map_or(Ok(true), |bits| bits.get(level).map(|b| b != 0))
    }
    /// Apply the optional MARGIN table after unpacking the base voltage.
    pub fn uv(self, level: usize, group: usize, trim: Option<Trim<'_>>) -> Result<u32> {
        let base = self.grid.value(level, group, STEP_UV)?;
        if let Some(trim) = trim {
            if trim.0.rows != self.grid.rows || trim.0.cols != self.grid.cols {
                return Err(Error::Value);
            }
            base.checked_add(trim.uv(level, group)?)
                .ok_or(Error::Overflow)
        } else {
            Ok(base)
        }
    }
}
/// One RCC table.
#[derive(Clone, Copy, Debug)]
pub struct Compensation<'a> {
    /// Manufacturing version identifier.
    pub version: u32,
    grid: Grid<'a>,
}
impl Compensation<'_> {
    /// Raw correction code.
    pub fn code(self, level: usize, group: usize) -> Result<u32> {
        self.grid.value(level, group, 1)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Voltage,
    Compensation,
}

/// Group of uniformly sized ASV or RCC tables with common level keys.
#[derive(Clone, Copy, Debug)]
pub struct Tables<'a> {
    groups: usize,
    levels: Words<'a>,
    data: &'a [u8],
    stride: usize,
    packed: bool,
    indices: bool,
    kind: Kind,
}
impl<'a> Tables<'a> {
    /// Number of manufacturing groups.
    #[must_use]
    pub const fn groups(self) -> usize {
        self.groups
    }
    /// Level keys in row order.
    #[must_use]
    pub const fn levels(self) -> Words<'a> {
        self.levels
    }
    /// Number of table versions.
    #[must_use]
    pub const fn len(self) -> usize {
        self.data.len() / self.stride
    }
    /// No versions are present.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.data.is_empty()
    }
    fn entry(self, index: usize, kind: Kind) -> Result<Read<'a>> {
        if self.kind != kind {
            return Err(Error::Mode);
        }
        if index >= self.len() {
            return Err(Error::Index);
        }
        let start = index * self.stride;
        Ok(Read(&self.data[start..start + self.stride]))
    }
    fn grid(self, src: Read<'a>) -> Result<Grid<'a>> {
        Grid::new(src, self.levels.len(), self.groups, self.packed)
    }
    /// Select an ASV table by ordinal.
    pub fn voltage(self, index: usize) -> Result<Voltage<'a>> {
        let mut src = self.entry(index, Kind::Voltage)?;
        let version = src.u32()?;
        let (boot, resume, enabled) = if self.indices {
            let level = |n: u32| match n {
                u32::MAX => Ok(None),
                i if (i as usize) < self.levels.len() => Ok(Some(i as usize)),
                _ => Err(Error::Index),
            };
            (
                level(src.u32()?)?,
                level(src.u32()?)?,
                Some(src.words(self.levels.len())?),
            )
        } else {
            (None, None, None)
        };
        Ok(Voltage {
            version,
            boot,
            resume,
            enabled,
            grid: self.grid(src)?,
        })
    }
    /// Select an RCC table by ordinal.
    pub fn compensation(self, index: usize) -> Result<Compensation<'a>> {
        let mut src = self.entry(index, Kind::Compensation)?;
        Ok(Compensation {
            version: src.u32()?,
            grid: self.grid(src)?,
        })
    }
}
impl<'a> Ect<'a> {
    /// ASV versions available for a named domain.
    pub fn asv(self, name: &str) -> Result<Tables<'a>> {
        self.tables(Kind::Voltage, name)
    }
    /// RCC versions available for a named domain.
    pub fn rcc(self, name: &str) -> Result<Tables<'a>> {
        self.tables(Kind::Compensation, name)
    }
    fn tables(self, kind: Kind, name: &str) -> Result<Tables<'a>> {
        let block = self.block(match kind {
            Kind::Voltage => "ASV",
            Kind::Compensation => "RCC",
        })?;
        let mut src = block.read(name)?;
        let groups = src.count()?;
        let n = src.count()?;
        let count = src.count()?;
        let levels = src.words(n)?;
        let indices = kind == Kind::Voltage && block.revision >= 2;
        let packed = block.revision >= if kind == Kind::Voltage { 3 } else { 2 };
        let header = if indices {
            span(n, 4)?.checked_add(12).ok_or(Error::Overflow)?
        } else {
            4
        };
        let size = span(span(n, groups)?, if packed { 1 } else { 4 })?;
        let stride = header.checked_add(size).ok_or(Error::Overflow)?;
        let data = src.take(span(count, stride)?)?;
        Ok(Tables {
            groups,
            levels,
            data,
            stride,
            packed,
            indices,
            kind,
        })
    }
    /// MARGIN correction table.
    pub fn margin(self, name: &str) -> Result<Trim<'a>> {
        let b = self.block("MARGIN")?;
        let mut src = b.read(name)?;
        let cols = src.count()?;
        let rows = src.count()?;
        Grid::new(src, rows, cols, b.revision >= 2).map(Trim)
    }
}
