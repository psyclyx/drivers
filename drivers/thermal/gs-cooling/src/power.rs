//! CPU cooling power model. Linux exynos_cpu_cooling.c uses integer
//! MHz and mV for dynamic power and a binned GEN table for leakage.
use crate::{Fault, Invalid, Result};
use clock::OperatingPoint;
use ect::Matrix;

/// Frequencies in cooling order. State zero is the fastest clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Levels<'a>(&'a [OperatingPoint]);
impl<'a> Levels<'a> {
    /// Check the caller's filtered, calibrated points once.
    pub fn new(points: &'a [OperatingPoint]) -> Result<Self> {
        if points.is_empty()
            || points.len() > u32::MAX as usize
            || points.iter().any(|p| p.khz == 0 || p.uv == 0)
            || points.windows(2).any(|w| w[0].khz <= w[1].khz)
        {
            return Err(Invalid::Table.into());
        }
        Ok(Self(points))
    }
    /// Largest state number.
    #[must_use]
    pub const fn maximum(self) -> u32 {
        self.0.len() as u32 - 1
    }
    /// Rate and nominal voltage for this cooling state.
    #[inline]
    pub fn point(self, state: u32) -> Result<OperatingPoint> {
        Ok(*self.0.get(state as usize).ok_or(Invalid::Level)?)
    }
    /// Slowest rate meeting a request, clamped at both ends. Linux get_level.
    #[inline]
    #[must_use]
    pub fn index(self, khz: u32) -> u32 {
        self.0.partition_point(|p| p.khz >= khz).saturating_sub(1) as u32
    }
    /// Upper state for one ECT THERMAL trip.
    #[must_use]
    pub fn limit(self, range: ect::Range) -> u32 {
        self.index(range.maximum)
    }
}

/// One point of the active CPU energy model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Energy {
    /// Frequency.
    pub khz: u32,
    /// Per-core dynamic power.
    pub microwatts: u32,
}

/// Per-core power source. A host may replace the active profile between samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dynamic<'a> {
    /// Dynamic power coefficient in the units used by cpufreq.
    Coefficient(u32),
    /// Ascending energy model, including any rates outside the CPU policy.
    Profile(&'a [Energy]),
}
impl Dynamic<'_> {
    /// The GEN table uses a flattened index. Linux exynos_cpufreq_cooling_register.
    pub fn coefficient(image: ect::Ect<'_>, index: usize) -> Result<Self> {
        let m = image.parameters("DTM_PWR_Coeff").map_err(Fault::Table)?;
        let cols = m.columns();
        if cols == 0 {
            return Err(Invalid::Table.into());
        }
        Ok(Self::Coefficient(
            m.get(index / cols, index % cols).map_err(Fault::Table)?,
        ))
    }
    fn validate(self) -> Result<()> {
        match self {
            Self::Coefficient(0) => return Err(Invalid::Power.into()),
            Self::Profile(p)
                if p.first().is_none_or(|e| e.khz == 0)
                    || p.windows(2)
                        .any(|w| w[0].khz >= w[1].khz || w[0].microwatts > w[1].microwatts) =>
            {
                return Err(Invalid::Table.into());
            }
            _ => (),
        }
        Ok(())
    }
}
/// Integer MHz and mV are truncated before multiplication, as in Linux.
#[inline]
pub fn dynamic(coefficient: u32, point: OperatingPoint) -> Result<u32> {
    milliwatts(product(coefficient, point))
}
/// Coefficient, MHz and mV squared. The largest does not fit in 64 bits.
#[inline]
pub(crate) fn product(coefficient: u32, point: OperatingPoint) -> u128 {
    let v = u128::from(point.uv / 1000);
    u128::from(coefficient) * (u128::from(point.khz / 1000) * v * v)
}
/// Whole mW in such a product. One beyond 64 bits is also far beyond the result.
#[inline]
pub(crate) fn milliwatts(product: u128) -> Result<u32> {
    let product = u64::try_from(product).map_err(|_| Invalid::Power)?;
    Ok(u32::try_from(product / 1_000_000_000).map_err(|_| Invalid::Power)?)
}

/// Per-CPU percent from elapsed and idle time deltas in matching units.
#[inline]
#[must_use]
pub const fn load(elapsed: u64, idle: u64) -> u32 {
    if elapsed <= idle {
        0
    } else {
        (100 * (elapsed - idle) as u128 / elapsed as u128) as u32
    }
}

const RATIOS: [u32; 16] = [
    0, 18, 22, 27, 33, 40, 49, 60, 73, 89, 108, 131, 159, 194, 232, 250,
];

/// Calibrated, signed GEN coefficients. Keep the two tables borrowed
/// and compute only the cell addressed by each sample.
#[derive(Clone, Copy, Debug)]
pub struct Leakage<'a> {
    volt_temp: Matrix<'a>,
    asv: Matrix<'a>,
    group: u8,
    ratio: u32,
}
fn cell(m: Matrix<'_>, i: usize, j: usize) -> Result<i32> {
    Ok(m.get(i, j).map_err(Fault::Table)?.cast_signed())
}
impl<'a> Leakage<'a> {
    /// VOLT_TEMP stores mV in column zero, degrees Celsius in row zero.
    /// ASV has one quadratic coefficient triplet per row, including
    /// the header. A zero IDS ratio selects the ASV group default.
    pub fn new(volt_temp: Matrix<'a>, asv: Matrix<'a>, group: u8, ratio: u32) -> Result<Self> {
        if volt_temp.rows() < 2
            || volt_temp.columns() < 2
            || asv.rows() != volt_temp.rows()
            || asv.columns() != 3
        {
            return Err(Invalid::Table.into());
        }
        let mut prev = 0;
        for i in 1..volt_temp.rows() {
            let mv = cell(volt_temp, i, 0)?;
            if mv <= prev {
                return Err(Invalid::Table.into());
            }
            prev = mv;
        }
        for j in 2..volt_temp.columns() {
            if cell(volt_temp, 0, j - 1)? >= cell(volt_temp, 0, j)? {
                return Err(Invalid::Table.into());
            }
        }
        let group = if group <= 15 { group } else { 0 };
        let ratio = if ratio == 0 {
            RATIOS[usize::from(group)]
        } else {
            ratio
        };
        Ok(Self {
            volt_temp,
            asv,
            group,
            ratio,
        })
    }

    /// Full-cluster static power in mW. Select the floor of both
    /// axes and clamp below the first and above the last calibration.
    #[inline]
    pub fn milliwatts(self, uv: u32, temperature_mc: i32) -> Result<u32> {
        let v = self.volt_temp;
        let mut i = 1;
        let mut j = 1;
        while i + 1 < v.rows() && cell(v, i + 1, 0)? <= (uv / 1000).cast_signed() {
            i += 1;
        }
        while j + 1 < v.columns() && cell(v, 0, j + 1)? <= temperature_mc / 1000 {
            j += 1;
        }
        let group = i128::from(self.group);
        let coef = |k| cell(self.asv, i, k).map(i128::from);
        let asv = ((coef(0)? * group + coef(1)?) * group + coef(2)?) / 100;
        let mw = i128::from(self.ratio) * i128::from(cell(v, i, j)?) * asv / 100_000;
        Ok(u32::try_from(mw).map_err(|_| Invalid::Power)?)
    }
}
/// Instantaneous cluster conditions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Observed CPU rate, zero when inactive.
    pub current_khz: u32,
    /// Thermal zone temperature in millidegrees Celsius.
    pub temperature_mc: i32,
    /// Number of online siblings.
    pub online: u8,
}

/// CPU power callbacks for one cpufreq policy.
#[derive(Clone, Copy, Debug)]
pub struct Power<'a> {
    levels: Levels<'a>,
    cores: u8,
    source: Dynamic<'a>,
    leakage: Option<Leakage<'a>>,
}
impl<'a> Power<'a> {
    /// Use the full number of related CPUs, including offline CPUs.
    pub fn new(
        levels: Levels<'a>,
        cores: u8,
        source: Dynamic<'a>,
        leakage: Option<Leakage<'a>>,
    ) -> Result<Self> {
        if cores == 0 {
            return Err(Invalid::Load.into());
        }
        source.validate()?;
        Ok(Self {
            levels,
            cores,
            source,
            leakage,
        })
    }
    /// Dynamic power per core in mW. Linux cpu_freq_to_power.
    #[inline]
    pub fn per_core(&self, khz: u32) -> Result<u32> {
        match self.source {
            Dynamic::Coefficient(c) => dynamic(c, self.levels.point(self.levels.index(khz))?),
            Dynamic::Profile(p) => {
                Ok(p[p.partition_point(|e| e.khz < khz).min(p.len() - 1)].microwatts / 1000)
            }
        }
    }
    fn leakage(&self, khz: u32, s: Sample) -> Result<u32> {
        if s.online > self.cores {
            return Err(Invalid::Load.into());
        }
        if s.online == 0 || khz == 0 {
            return Ok(0);
        }
        let Some(leakage) = self.leakage else {
            return Ok(0);
        };
        let p = self.levels.point(self.levels.index(khz))?;
        if p.khz != khz {
            return Err(Invalid::Level.into());
        }
        let full = leakage.milliwatts(p.uv, s.temperature_mc)?;
        Ok((u64::from(full) * (u64::from(s.online) + 1) / (u64::from(self.cores) + 1)) as u32)
    }
    fn total(&self, khz: u32, s: Sample, percent: u32) -> Result<u32> {
        let leakage = self.leakage(khz, s)?;
        let active = u64::from(self.per_core(khz)?) * u64::from(percent) / 100;
        Ok(u32::try_from(active + u64::from(leakage)).map_err(|_| Invalid::Power)?)
    }
    /// Estimated current consumption in mW. Sum one [load] per online CPU.
    #[inline]
    pub fn requested(&self, s: Sample, total_load: u32) -> Result<u32> {
        if s.online > self.cores || total_load > 100 * u32::from(s.online) {
            return Err(Invalid::Load.into());
        }
        if s.current_khz == 0 || s.online == 0 {
            return Ok(0);
        }
        self.total(s.current_khz, s, total_load)
    }
    /// Power at full utilization in this cooling state. Static power
    /// accounts for offline CPUs while the dynamic term covers all cores.
    #[inline]
    pub fn state_power(&self, state: u32, s: Sample) -> Result<u32> {
        self.total(
            self.levels.point(state)?.khz,
            s,
            100 * u32::from(self.cores),
        )
    }
    /// Convert a zone budget in mW to a cooling state after subtracting
    /// leakage at the current rate. Linux cpufreq_power2state rounds
    /// upward to the next energy point.
    #[inline]
    pub fn power_state(&self, mw: u32, s: Sample) -> Result<u32> {
        let budget = mw.saturating_sub(self.leakage(s.current_khz, s)?) / u32::from(self.cores);
        match self.source {
            Dynamic::Profile(p) => {
                let i = p.partition_point(|e| e.microwatts / 1000 < budget);
                Ok(self.levels.index(p[i.min(p.len() - 1)].khz))
            }
            Dynamic::Coefficient(c) => {
                for (i, &p) in self.levels.0.iter().enumerate().skip(1) {
                    if budget > dynamic(c, p)? {
                        return Ok(i as u32 - 1);
                    }
                }
                Ok(self.levels.maximum())
            }
        }
    }
}
