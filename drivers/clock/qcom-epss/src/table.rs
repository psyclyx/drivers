//! Firmware-published performance rows with duplicate termination.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    regs::read,
    regs::{L3_LUT, LUT_CORE_COUNT, LUT_L_VAL, LUT_SRC, LUT_VOLT, REG_FREQ_LUT, REG_VOLT_LUT},
};
use hw::Mmio;
/// EPSS and CPUCP table depth.
pub const ROWS: usize = 40;
/// Input rates in hertz before division.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Inputs {
    /// Oscillator.
    pub xo: u32,
    /// Alternate PLL.
    pub alternate: u32,
}

impl Inputs {
    pub(crate) const fn valid(self) -> bool {
        self.xo > 0 && self.alternate >= 2
    }
    /// Resolve a frequency LUT word. CPUCP uses a single source bit.
    #[inline]
    pub const fn rate(self, word: u32, l3: bool) -> u64 {
        let src = if l3 { 1 << 30 } else { LUT_SRC };
        if word & src == 0 {
            (self.alternate / 2) as u64
        } else {
            self.xo as u64 * (word & LUT_L_VAL) as u64
        }
    }
}
/// One firmware performance step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    /// Requested rate.
    pub hz: u64,
    /// Microvolts for CPU, zero for L3.
    pub uv: u32,
    /// Firmware core count for CPU, zero for L3.
    pub cores: u8,
    /// Performance state.
    pub index: u8,
    /// Entry requires explicit boost permission.
    pub boost: bool,
}

/// Validated prefix of the hardware table.
pub struct Table {
    points: [Point; ROWS],
    len: u8,
}
impl Table {
    pub(crate) const fn empty() -> Self {
        Self {
            points: [Point {
                hz: 0,
                uv: 0,
                cores: 0,
                index: 0,
                boost: false,
            }; ROWS],
            len: 0,
        }
    }
    /// Points in hardware index order.
    pub fn points(&self) -> &[Point] {
        &self.points[..self.len as usize]
    }
    /// Select the first eligible hardware index meeting a floor.
    #[inline]
    pub fn select(&self, hz: u64, boost: bool) -> Result<Point> {
        self.points()
            .iter()
            .find(|p| p.hz >= hz && (boost || !p.boost))
            .copied()
            .ok_or(Error::Unsupported(Unsupported::Rate(hz)))
    }
    // linux: qcom_cpufreq_hw_read_lut and qcom_cpucp_l3_probe.
    pub(crate) fn load(
        &mut self,
        m: &impl Mmio,
        inputs: Inputs,
        rows: u8,
        cores: u8,
    ) -> Result<()> {
        self.len = 0;
        if !inputs.valid() || !(1..=ROWS as u8).contains(&rows) || cores > 7 {
            return Err(Error::Invalid(Invalid::Config));
        }
        let l3 = cores == 0;
        for index in 0..rows {
            let i = index as usize;
            let reg = if l3 { L3_LUT } else { REG_FREQ_LUT };
            let word = read(m, reg.at(i, 4))?;
            let hz = inputs.rate(word, l3);
            let count = if l3 {
                0
            } else {
                ((word & LUT_CORE_COUNT) >> 16) as u8
            };
            if i > 0 {
                let prev = self.points[i - 1];
                if prev.hz == hz && prev.cores == count {
                    break;
                }
                if prev.hz > hz {
                    return Err(Error::Device(Fault::Table(index)));
                }
            }
            let uv = if l3 {
                0
            } else {
                (read(m, REG_VOLT_LUT.at(i, 4))? & LUT_VOLT) * 1000
            };
            if hz == 0 || (!l3 && (uv == 0 || count > cores)) {
                return Err(Error::Device(Fault::Table(index)));
            }
            self.points[i] = Point {
                hz,
                cores: count,
                uv,
                index,
                boost: count != cores,
            };
            self.len += 1;
        }
        if !l3 && self.points().iter().all(|p| p.boost) {
            return Err(Error::Device(Fault::Table(0)));
        }
        Ok(())
    }
}
pub(crate) fn floor(d: clock::Demand) -> Result<u64> {
    match d {
        clock::Demand::Rate(0) => Err(Error::Invalid(Invalid::Rate)),
        clock::Demand::Rate(hz) => Ok(hz),
        clock::Demand::Gate | clock::Demand::Off => Ok(0),
    }
}
