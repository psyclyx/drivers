//! Optional SPMIC temperature history and spike reporting.
//! linux: s2mpg15_spmic_temp_update and get_filtered_temp.
use super::{Diag, I2c, Result, Rounding, Sleep, Thermometer};
use core::time::Duration;
use hw::{Instant, time::ms};

/// Consecutive conversions at the same temperature occupy one entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Monotonic time of the first observation in the run.
    pub first: Instant,
    /// First 12-bit measurement.
    pub raw: u16,
    /// Calibrated millidegrees Celsius.
    pub temperature: i32,
    /// Number of observations including the first.
    pub count: u32,
}

/// Sensor data plus an optional diagnostic substitution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Actual ADC code.
    pub raw: u16,
    /// Unfiltered millidegrees Celsius for control and trip decisions.
    pub temperature: i32,
    /// Diagnostic temperature in millidegrees Celsius. A short extreme
    /// high reading can report the preceding temperature here.
    pub reported: i32,
}

/// One history per sensor. Drop it across a reset or calibration change.
/// The ordinary `thermal::Sensor` path always returns the measurement.
pub struct Monitor<'a> {
    channel: Thermometer<'a>,
    maximum: i32,
    hold: Duration,
    samples: [Option<Entry>; 5],
}
impl<'a> Monitor<'a> {
    /// SPMIC_ERR_READING_IGNORE_TIME_MSEC.
    pub const LINUX_HOLD: Duration = ms(30_000);
    /// Caller supplies the high outlier limit in millidegrees Celsius.
    /// A zero hold leaves reporting unfiltered.
    pub const fn new(channel: Thermometer<'a>, maximum: i32, hold: Duration) -> Self {
        Self {
            channel,
            maximum,
            hold,
            samples: [None; 5],
        }
    }
    /// Last five distinct temperatures, newest first.
    pub fn history(&self) -> impl Iterator<Item = &Entry> {
        self.samples.iter().flatten()
    }
    /// Read and log a complete conversion. Never substitute a previous
    /// sample for a failed transfer, an inactive input or an empty history.
    pub async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Reading> {
        let raw = self.channel.pmic.ntc_code(b, h, self.channel.index).await?;
        let temperature = self
            .channel
            .curve
            .temperature_rounded(u32::from(raw), Rounding::Hotter);
        let now = h.now();
        let first = if let Some(last) = &mut self.samples[0]
            && last.temperature == temperature
        {
            last.count = last.count.saturating_add(1);
            last.first
        } else {
            self.samples.rotate_right(1);
            self.samples[0] = Some(Entry {
                first: now,
                raw,
                temperature,
                count: 1,
            });
            now
        };
        let reported = if temperature > self.maximum && now.since(first) < self.hold {
            self.samples[1].map_or(temperature, |last| last.temperature)
        } else {
            temperature
        };
        Ok(Reading {
            raw,
            temperature,
            reported,
        })
    }
}
