//! Temperature-dependent pack data.
//!
//! linux: qg-profile-lib.c and qg-battery-profile.c. Column labels are
//! whole degrees Celsius. Public readings are millidegrees Celsius like
//! the other gauge interfaces. Interpolation uses the gauge's 0.1 °C
//! resolution. State of charge is in basis points throughout.
//!
//! Use separate [`Profile`] values for charging (V1 and FCC1) and
//! discharging (V2 and FCC2). The caller supplies all tables for the
//! identified pack. Y and Z characterization data use [`Table::value`].
use crate::{Invalid, Result, charge::Charge};

/// Whole-kilohm convention used to match pack profiles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rounding {
    /// Qualcomm's integer division.
    Down,
    /// Oplus rounds half a kilohm upward before profile matching.
    Nearest,
}

/// One qualified reading of a battery-ID pin. This resistor alone
/// does not authenticate a battery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryId {
    microvolts: u32,
    ohms: u32,
}
impl BatteryId {
    /// PMIC5 100 kΩ bias to 1.875 V. Match the intermediate millivolts
    /// and truncated ratio in qpnp-qg.c get_batt_id_ohm. Return None for
    /// a grounded pin, an open circuit or an unrepresentable ratio.
    pub const fn from_uv(microvolts: u32) -> Option<Self> {
        let mv = microvolts / 1000;
        if mv == 0 {
            return None;
        }
        let ratio = 1_875_000 / mv;
        if ratio <= 1000 {
            return None;
        }
        let divisor = ratio - 1000;
        let ohms = (100_000_000 + divisor / 2) / divisor;
        Some(Self { microvolts, ohms })
    }
    /// Original reading for voltage-based identification.
    pub const fn microvolts(self) -> u32 {
        self.microvolts
    }
    /// Resistance rounded to the nearest ohm.
    pub const fn ohms(self) -> u32 {
        self.ohms
    }
    /// Choose a caller-supplied profile using the matching convention.
    /// linux: qg_setup_battery and qg_load_battery_profile.
    pub fn profile(
        self,
        ids: &[Id<'_>],
        tolerance_percent: u8,
        age: Option<u32>,
        rounding: Rounding,
    ) -> Option<usize> {
        let bias = if rounding == Rounding::Nearest {
            500
        } else {
            0
        };
        select(ids, self.ohms + bias, tolerance_percent, age)
    }
}

/// Resistance and optional aging index of one available pack profile.
#[derive(Debug, Clone, Copy)]
pub struct Id<'a> {
    /// Accepted nominal ID resistances in kΩ.
    pub kohm: &'a [u32],
    /// Age level, zero for a profile without an age attribute.
    pub age: u32,
}

/// Index of the closest in-tolerance profile. Ties choose the first.
/// When selecting by age, the last matching age wins and the first
/// in-tolerance profile is the fallback. The caller must first qualify
/// the measurement. linux: of_batterydata_get_best_profile and
/// of_batterydata_get_best_aged_profile.
pub fn select(
    ids: &[Id<'_>],
    measured_ohm: u32,
    tolerance_percent: u8,
    age: Option<u32>,
) -> Option<usize> {
    if tolerance_percent > 100 {
        return None;
    }
    let measured = measured_ohm / 1000;
    let mut best = None;
    let mut distance = u32::MAX;
    for (i, id) in ids.iter().enumerate() {
        for &nominal in id.kohm {
            let delta = measured.abs_diff(nominal);
            let tolerance = u64::from(nominal) * u64::from(tolerance_percent) / 100;
            if u64::from(delta) > tolerance {
                continue;
            }
            if let Some(level) = age {
                if best.is_none() || level == id.age {
                    best = Some(i);
                }
                break;
            }
            if best.is_none() || delta < distance {
                best = Some(i);
                distance = delta;
            }
        }
    }
    best
}

// Truncate the signed change toward the first point, as for C division.
// Use magnitudes to keep the product defined across the whole input range.
fn interpolate(y0: u16, x0: i32, y1: u16, x1: i32, x: i32) -> u16 {
    if x == x0 || y0 == y1 {
        return y0;
    }
    if x == x1 || x1 == x0 {
        return y1;
    }
    let width = x1.abs_diff(x0);
    let distance = x.abs_diff(x0).min(width);
    let amount = (u64::from(y1.abs_diff(y0)) * u64::from(distance) / u64::from(width)) as u16;
    if y1 >= y0 { y0 + amount } else { y0 - amount }
}

fn ascending(t: &[i16]) -> bool {
    !t.is_empty() && t.windows(2).all(|p| p[0] < p[1])
}

#[derive(Debug, Clone, Copy)]
struct Columns {
    low: usize,
    high: usize,
    start: i32,
    end: i32,
    temperature: i32,
}
impl Columns {
    fn new(labels: &[i16], temperature_mc: i32) -> Self {
        let temperature = temperature_mc / 100;
        let degree = |label: i16| i32::from(label) * 10;
        let high = labels
            .partition_point(|&v| degree(v) < temperature)
            .min(labels.len() - 1);
        let end = degree(labels[high]);
        let low = if temperature >= end {
            high
        } else {
            high.saturating_sub(1)
        };
        Self {
            low,
            high,
            start: degree(labels[low]),
            end,
            temperature,
        }
    }
    fn mix(self, a: u16, b: u16) -> u16 {
        interpolate(a, self.start, b, self.end, self.temperature)
    }
    fn at(self, row: &[u16]) -> u16 {
        self.mix(row[self.low], row[self.high])
    }
}

/// Single-row full charge capacity (FCC) table.
#[derive(Debug, Clone, Copy)]
pub struct Capacity<'a> {
    degrees: &'a [i16],
    mah: &'a [u16],
}
impl<'a> Capacity<'a> {
    /// One capacity in mAh per increasing temperature label.
    pub fn new(degrees: &'a [i16], mah: &'a [u16]) -> Result<Self> {
        if degrees.len() != mah.len() || !ascending(degrees) {
            return Err(Invalid::Curve.into());
        }
        Ok(Self { degrees, mah })
    }
    /// Interpolate and apply the QG nominal capacity range.
    pub fn nominal_uah(self, temperature_mc: i32) -> u32 {
        let mah = Columns::new(self.degrees, temperature_mc).at(self.mah);
        u32::from(mah.clamp(100, 16_000)) * 1000
    }
}

/// Rectangular table with descending state-of-charge rows and ascending
/// temperature columns. Values retain the units of their measurement.
#[derive(Debug, Clone, Copy)]
pub struct Table<'a> {
    degrees: &'a [i16],
    soc: &'a [u16],
    data: &'a [u16],
}
impl<'a> Table<'a> {
    /// Validate a row-major array. The fastest varying axis is temperature.
    pub fn new(degrees: &'a [i16], soc: &'a [u16], data: &'a [u16]) -> Result<Self> {
        if !ascending(degrees)
            || soc.is_empty()
            || soc[0] > 10_000
            || !soc.windows(2).all(|p| p[0] > p[1])
            || soc.len().checked_mul(degrees.len()) != Some(data.len())
        {
            return Err(Invalid::Curve.into());
        }
        Ok(Self { degrees, soc, data })
    }
    fn row(self, i: usize) -> &'a [u16] {
        let width = self.degrees.len();
        &self.data[i * width..(i + 1) * width]
    }
    fn bounds(self, soc: u16) -> (usize, usize) {
        let low = self
            .soc
            .partition_point(|&v| v > soc)
            .min(self.soc.len() - 1);
        let high = if soc <= self.soc[low] {
            low
        } else {
            low.saturating_sub(1)
        };
        (high, low)
    }
    /// Interpolate each row at the supplied temperature, then between
    /// rows at the given state of charge. Clamp outside either axis.
    pub fn value(self, temperature_mc: i32, soc: u16) -> u16 {
        let cols = Columns::new(self.degrees, temperature_mc);
        let (a, b) = self.bounds(soc);
        interpolate(
            cols.at(self.row(a)),
            i32::from(self.soc[a]),
            cols.at(self.row(b)),
            i32::from(self.soc[b]),
            i32::from(soc),
        )
    }
}

/// Open-circuit voltage (OCV) in 100 µV table units.
#[derive(Debug, Clone, Copy)]
pub struct Ocv<'a>(Table<'a>);
impl<'a> Ocv<'a> {
    /// Require a usable inverse at each temperature. Adjacent columns
    /// must overlap, so at least one contains any interior sample.
    pub fn new(table: Table<'a>) -> Result<Self> {
        let last = table.soc.len() - 1;
        for j in 0..table.degrees.len() {
            let full = table.row(0)[j];
            let empty = table.row(last)[j];
            if empty == 0
                || full <= empty
                || (1..=last).any(|i| table.row(i)[j] > table.row(i - 1)[j])
                || (j > 0 && (full < table.row(last)[j - 1] || empty > table.row(0)[j - 1]))
            {
                return Err(Invalid::Curve.into());
            }
        }
        Ok(Self(table))
    }
    /// Open-circuit voltage, saturated to the QG range.
    pub fn voltage_uv(self, temperature_mc: i32, soc: u16) -> u32 {
        u32::from(self.0.value(temperature_mc, soc)).clamp(20_000, 50_000) * 100
    }
    /// QG slope in table units per full scale, using the segment at
    /// higher charge on an exact interior breakpoint.
    pub fn slope(self, temperature_mc: i32, soc: u16) -> u16 {
        let t = self.0;
        let cols = Columns::new(t.degrees, temperature_mc);
        let b = t
            .soc
            .partition_point(|&v| v > soc)
            .clamp(1, t.soc.len() - 1);
        let a = b - 1;
        let high = cols.at(t.row(a));
        let low = cols.at(t.row(b));
        let span = u32::from(t.soc[a] - t.soc[b]);
        (u32::from(high.saturating_sub(low).max(1)) * 10_000 / span).clamp(1, 50_000) as u16
    }
    // linux: qg_interpolate_soc. At an exact temperature the division
    // runs from low to high voltage. Between columns it runs the other
    // way, changing the rounding by up to one basis point.
    fn invert(self, column: usize, ocv: u16, single: bool) -> Option<u16> {
        let t = self.0;
        if ocv > t.row(0)[column] {
            return None;
        }
        for i in 1..t.soc.len() {
            let low = t.row(i)[column];
            if ocv >= low {
                let high = i32::from(t.row(i - 1)[column]);
                let low = i32::from(low);
                let (a, b) = (t.soc[i - 1], t.soc[i]);
                return Some(if single {
                    if i32::from(ocv) == low {
                        b
                    } else {
                        interpolate(b, low, a, high, i32::from(ocv))
                    }
                } else {
                    interpolate(a, high, b, low, i32::from(ocv))
                });
            }
        }
        None
    }

    /// State of charge in basis points from a qualified open-circuit
    /// sample. Use the high-temperature full endpoint and the
    /// low-temperature empty endpoint, as in the gauge driver.
    pub fn soc(self, temperature_mc: i32, ocv_uv: u32) -> u16 {
        let t = self.0;
        let c = Columns::new(t.degrees, temperature_mc);
        let ocv = u16::try_from(ocv_uv / 100).unwrap_or(u16::MAX);
        let last = t.soc.len() - 1;
        if ocv >= t.row(0)[c.high] {
            return t.soc[0];
        }
        if ocv <= t.row(last)[c.low] {
            return t.soc[last];
        }
        if c.low == c.high {
            return self.invert(c.low, ocv, true).unwrap_or(t.soc[last]);
        }
        match (
            self.invert(c.low, ocv, false),
            self.invert(c.high, ocv, false),
        ) {
            (Some(a), Some(b)) if a != 0 && b != 0 => c.mix(a, b),
            (_, Some(b)) if b != 0 => b,
            (Some(a), _) => a,
            _ => t.soc[last],
        }
    }
    /// Whole-percent result used by lookup_soc_ocv, rounded to nearest.
    pub fn percent(self, temperature_mc: i32, ocv_uv: u32) -> u8 {
        ((self.soc(temperature_mc, ocv_uv) + 50) / 100) as u8
    }
}

/// One charge or discharge profile for the identified pack.
#[derive(Debug, Clone, Copy)]
pub struct Profile<'a> {
    /// Voltage table for the applicable direction.
    pub voltage: Ocv<'a>,
    /// Full charge capacity for the same direction.
    pub capacity: Capacity<'a>,
}
impl Profile<'_> {
    /// Seed signed FIFO integration from a qualified S3 or S7 reading.
    pub fn seed(self, temperature_mc: i32, ocv_uv: u32) -> Result<Charge> {
        Charge::new(
            self.capacity.nominal_uah(temperature_mc),
            self.voltage.soc(temperature_mc, ocv_uv),
        )
    }
}

#[cfg(kani)]
mod proofs {
    #[kani::proof]
    #[kani::unwind(7)]
    fn matrix_indices() {
        let degrees = [-10, 0, 25, 50];
        let rows = [10_000, 7500, 3000, 0];
        let data = [0u16; 16];
        let t = super::Table::new(&degrees, &rows, &data).unwrap();
        let mc: i32 = kani::any();
        let bp: u16 = kani::any();
        let c = super::Columns::new(&degrees, mc);
        let (a, b) = t.bounds(bp);
        assert!(a <= b && b <= a + 1 && b < rows.len());
        assert!(c.low <= c.high && c.high <= c.low + 1 && c.high < degrees.len());
        assert_eq!(t.row(b).len(), degrees.len());
        if a != b {
            assert!(rows[a] > bp && bp > rows[b]);
        }
        if c.low != c.high {
            assert!(c.start < c.temperature && c.temperature < c.end);
        }
    }
}
