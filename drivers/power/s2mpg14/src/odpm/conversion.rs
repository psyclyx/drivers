//! ODPM scales and sampling periods. linux: drivers/iio/power/odpm.c.
use crate::meter::{Quantity, Rate, Scale};
use core::time::Duration;

/// Unit per ADC code in the PMIC's unsigned Q30 format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resolution {
    current: u32,
    power: u32,
}
impl Resolution {
    /// An unconnected channel contributes no power.
    pub const OFF: Self = Self {
        current: 0,
        power: 0,
    };
    /// Internal current monitor.
    pub fn internal(scale: Scale) -> Self {
        Self {
            current: scale.milli_q30(Quantity::Current),
            power: scale.milli_q30(Quantity::Power),
        }
    }
    /// External VSEN resistor in microohms. Reject zero and any
    /// resolution that cannot be represented by the PMIC interface.
    pub fn shunt(micro_ohms: u32) -> Option<Self> {
        // EXTERNAL_RESOLUTION_VRAIL and VSHUNT in Q30. Keep the
        // intermediate division before conversion as in the driver.
        const VRAIL: u64 = 2_359_872_035;
        const VSHUNT: u64 = 852_089_084;
        let r = u64::from(micro_ohms);
        let current = (10_000 * VSHUNT).checked_div(r)?;
        let power = (VRAIL * VSHUNT * 8 / r).checked_mul(10)? >> 30;
        Some(Self {
            current: current.try_into().ok()?,
            power: power.try_into().ok()?,
        })
    }
    /// Milliamps or milliwatts per code with thirty fractional bits.
    pub const fn milli_q30(self, quantity: Quantity) -> u32 {
        match quantity {
            Quantity::Current => self.current,
            Quantity::Power => self.power,
        }
    }
    /// Convert a 21-bit filtered sample to microamps or microwatts.
    pub fn filtered(self, quantity: Quantity, code: u32) -> Option<u64> {
        if code >= 1 << 21 {
            return None;
        }
        Some((u64::from(code) * u64::from(self.milli_q30(quantity)) * 1000) >> 30)
    }
    /// Convert a 41-bit power sum to microjoules. The period is in
    /// milliseconds with 22 fractional bits, so mW × ms gives µJ.
    pub fn energy_uj(self, sum: u64, rate: Frequency) -> Option<u64> {
        if sum >= 1 << 41 {
            return None;
        }
        let period = (1_000_000_000u64 << 22) / u64::from(rate.microhertz);
        let energy = u128::from(sum) * u128::from(self.power) * u128::from(period);
        Some((energy >> 52) as u64)
    }
}

/// Why a sampling frequency was chosen. All cases but `Measured`
/// use the nominal rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Counter and elapsed time are consistent.
    Measured,
    /// Fewer than 20 samples or under one millisecond.
    Short,
    /// Capturing the measurement took at least 100 ms.
    Late,
    /// Estimate below seven eighths of the selected rate.
    Slow,
    /// Estimate above nine eighths. Coordinate a meter reset with
    /// the thermistor user before starting a fresh interval.
    Fast,
}
/// Effective internal clock for one accumulation interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frequency {
    microhertz: u32,
    source: Source,
}
impl Frequency {
    /// linux: odpm_estimate_sampling_frequency. Measure elapsed time
    /// between ASYNC writes, including system sleep. Latency ends at
    /// the current ASYNC write, before reading out the sums.
    pub fn estimate(rate: Rate, count: u32, elapsed: Duration, latency: Duration) -> Self {
        let nominal = rate.microhertz();
        let ms = elapsed.as_millis();
        let source = if count < 20 || ms == 0 {
            Source::Short
        } else if latency.as_millis() >= 100 {
            Source::Late
        } else {
            let measured = u128::from(count) * 1_000_000_000 / ms;
            if measured < u128::from(nominal) * 7 / 8 {
                Source::Slow
            } else if measured > u128::from(nominal) * 9 / 8 {
                Source::Fast
            } else {
                return Self {
                    microhertz: measured as u32,
                    source: Source::Measured,
                };
            }
        };
        Self {
            microhertz: nominal,
            source,
        }
    }
    /// Sampling rate in microhertz.
    pub const fn microhertz(self) -> u32 {
        self.microhertz
    }
    /// Whether the estimate passed all checks.
    pub const fn source(self) -> Source {
        self.source
    }
}

#[cfg(kani)]
#[kani::proof]
fn one_second_frequency_window() {
    let count: u32 = kani::any();
    let late = if kani::any() { 100 } else { 99 };
    let f = Frequency::estimate(
        Rate::Hz125,
        count,
        Duration::from_secs(1),
        Duration::from_millis(late),
    );
    let expected = match count {
        0..=19 => Source::Short,
        _ if late == 100 => Source::Late,
        20..=109 => Source::Slow,
        110..=140 => Source::Measured,
        _ => Source::Fast,
    };
    assert_eq!(f.source(), expected);
    if f.source() == Source::Measured {
        assert_eq!(f.microhertz(), count * 1_000_000);
    } else {
        assert_eq!(f.microhertz(), 125_000_000);
    }
}

#[cfg(kani)]
#[kani::proof]
fn filtered_resolution_bounds() {
    let code: u32 = kani::any();
    let scale = Resolution {
        current: kani::any(),
        power: kani::any(),
    };
    let quantity = if kani::any() {
        Quantity::Current
    } else {
        Quantity::Power
    };
    match scale.filtered(quantity, code) {
        None => assert!(code >= 1 << 21),
        Some(result) => {
            assert!(code < 1 << 21);
            assert!(result < 1 << 33);
        }
    }
}
