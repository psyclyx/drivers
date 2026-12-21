//! On-device power metering. linux: drivers/iio/power/odpm.c.
//! Use one [Counter] per PMIC. The caller provides the wiring, shunts
//! and which rails are disconnected for suspend.
use crate::{
    Chip, Controller, Fault, Invalid, Result,
    meter::{Accumulated, CHANNELS, Input, Meter, Quantity, Rate},
};
use core::time::Duration;
use hw::{Diag, Instant, Sleep};
use i2c::I2c;
mod conversion;
pub use conversion::{Frequency, Resolution, Source};

/// Twelve-channel operating configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Internal sampling frequency, also used for energy conversion.
    pub internal: Rate,
    /// External sampling frequency, at most 125 Hz.
    pub external: Rate,
    /// Supply, shunt or disconnected input per channel. Voltage-only
    /// sources are not power measurements.
    pub inputs: [Input; CHANNELS],
    /// Sense resistors indexed by external shunt number.
    pub shunts_uohm: [u32; 3],
    /// Channel bitmap. Disconnected channels contribute no sleep energy.
    pub disable_in_sleep: u16,
}

/// Validated routing and calibration. Immutable for one run of a counter.
#[derive(Debug)]
pub struct Plan {
    chip: Chip,
    meter: Meter,
    sleep_mask: u16,
    sleep_bucks: u16,
    scale: [Resolution; CHANNELS],
}
impl Plan {
    /// Validate every mux, resistor and sampling field without I/O.
    pub fn new(chip: Chip, cfg: Config) -> Result<Self> {
        if cfg.disable_in_sleep >> CHANNELS != 0 || cfg.external as u8 > Rate::Hz125 as u8 {
            return Err(Invalid::Sample.into());
        }
        let mut meter = Meter {
            internal: cfg.internal,
            external: cfg.external,
            bucks: 0,
            external_mask: 0,
            inputs: cfg.inputs,
            current_acc: 0,
            current_lpf: 0,
        };
        let mut sleep_bucks = 0;
        let mut scale = [Resolution::OFF; CHANNELS];
        for (i, (slot, input)) in scale.iter_mut().zip(cfg.inputs).enumerate() {
            let code = input.select(chip)?;
            *slot = match input {
                Input::Off => Resolution::OFF,
                Input::Supply(rail) => {
                    // Buck mux codes are one-based BUCKEN indices. A
                    // duplicate consumer can keep an output sampled.
                    if (1..=16).contains(&code) {
                        let bit = 1 << (code - 1);
                        meter.bucks |= bit;
                        if cfg.disable_in_sleep & (1 << i) == 0 {
                            sleep_bucks |= bit;
                        }
                    }
                    Resolution::internal(chip.scale(rail)?)
                }
                Input::Shunt(n) => {
                    meter.external_mask |= 1 << n;
                    Resolution::shunt(cfg.shunts_uohm[usize::from(n)]).ok_or(Invalid::Sample)?
                }
                Input::Sense(_) | Input::Battery => return Err(Invalid::Channel.into()),
            };
        }
        Ok(Self {
            chip,
            meter,
            sleep_mask: cfg.disable_in_sleep,
            sleep_bucks,
            scale,
        })
    }
    /// Active measurement settings, for inspection or restoring an
    /// interrupted handoff.
    pub const fn meter(&self) -> &Meter {
        &self.meter
    }
    /// Channel conversions in mux order.
    pub const fn scales(&self) -> &[Resolution; CHANNELS] {
        &self.scale
    }
    /// Latest capture before the 20-bit counter could wrap at nine
    /// eighths of the selected sample rate. Allow for scheduling latency.
    pub fn max_interval(&self) -> Duration {
        let max_hz_u = u64::from(self.meter.internal.microhertz()) * 9 / 8;
        Duration::from_micros(0x000f_ffff * 1_000_000_000_000 / max_hz_u)
    }
    // linux: odpm_suspend_resume_operations. Drop muxes before buck
    // monitors on suspend and restore the monitors first on resume.
    async fn route<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
        sleep: bool,
    ) -> Result<()> {
        let change = self.sleep_bucks != self.meter.bucks;
        if !sleep && change {
            p.buck_channels(b, h, self.meter.bucks).await?;
        }
        for (i, input) in self.meter.inputs.iter().enumerate() {
            if self.sleep_mask & (1 << i) != 0 {
                let code = if sleep { 0 } else { input.select(self.chip)? };
                p.meter_mux(b, h, i, code).await?;
            }
        }
        if sleep && change {
            p.buck_channels(b, h, self.sleep_bucks).await?;
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Window {
    start: Instant,
    sleep: bool,
}

/// One complete interval. Values are in channel order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interval {
    /// Time the adapter acknowledged the snapshot.
    pub at: Instant,
    /// Internal conversion count.
    pub samples: u32,
    /// Effective internal clock and any timing anomaly.
    pub frequency: Frequency,
    /// Energy in microjoules accumulated during this interval.
    pub energy_uj: [u64; CHANNELS],
}

/// Exclusive software owner of the PMIC accumulator. The clock must
/// continue across sleep. Do not reset the meter, change a mux or take
/// independent snapshots between calls. Re-run [Self::start] after
/// cancellation, reset or NTC reconfiguration to discard the partial
/// interval. Committed totals survive that operation.
pub struct Counter<'a> {
    plan: &'a Plan,
    totals: [u64; CHANNELS],
    window: Option<Window>,
}
impl<'a> Counter<'a> {
    /// Start at zero with no active interval.
    pub const fn new(plan: &'a Plan) -> Self {
        Self {
            plan,
            totals: [0; CHANNELS],
            window: None,
        }
    }
    /// Cumulative microjoules across all complete intervals.
    pub const fn totals_uj(&self) -> &[u64; CHANNELS] {
        &self.totals
    }
    /// No deadline means a fresh [Self::start] is needed.
    pub fn deadline(&self) -> Option<Instant> {
        self.window.map(|w| w.start + self.plan.max_interval())
    }
    fn check(&self, p: &Controller) -> Result<()> {
        p.running()?;
        if self.plan.chip != p.chip() {
            return Err(Invalid::Setting.into());
        }
        Ok(())
    }
    /// Apply the active plan and discard the pre-existing accumulator.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.check(p)?;
        self.window = None;
        p.configure_meter(b, h, &self.plan.meter).await?;
        let start = p
            .trigger_snapshot(b, h, self.plan.meter.internal.acquisition())
            .await?;
        self.window = Some(Window {
            start,
            sleep: false,
        });
        Ok(())
    }
    /// Select and sample all filtered channels in microamps or microwatts.
    /// The selection persists. Retry after a failed or interrupted change.
    /// The energy interval is independent of the low-pass filters.
    pub async fn filtered<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
        quantity: Quantity,
    ) -> Result<[u64; CHANNELS]> {
        self.check(p)?;
        let current = self.window.ok_or(Invalid::State)?;
        p.filter_mode(b, h, quantity, self.plan.meter.internal)
            .await?;
        let mut values = [0; CHANNELS];
        for (i, value) in values.iter_mut().enumerate() {
            if self.plan.scale[i] != Resolution::OFF
                && !(current.sleep && self.plan.sleep_mask & (1 << i) != 0)
            {
                let raw = p.filtered(b, h, i as u8).await?;
                *value = self.plan.scale[i]
                    .filtered(quantity, raw)
                    .ok_or(Fault::Sample)?;
            }
        }
        Ok(values)
    }
    /// Read and commit one interval. Works during either active or
    /// suspended sampling.
    pub async fn refresh<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
    ) -> Result<Interval> {
        self.check(p)?;
        let current = self.window.take().ok_or(Invalid::State)?;
        let interval = self.capture(p, b, h, current).await?;
        self.window = Some(Window {
            start: interval.at,
            ..current
        });
        Ok(interval)
    }
    /// Commit active energy and disconnect selected channels. If routing
    /// fails, the complete active interval stays in [Self::totals_uj].
    pub async fn suspend<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
    ) -> Result<Interval> {
        self.check(p)?;
        let Some(w @ Window { sleep: false, .. }) = self.window else {
            return Err(Invalid::State.into());
        };
        self.window = None;
        let active = self.capture(p, b, h, w).await?;
        self.plan.route(p, b, h, true).await?;
        self.window = Some(Window {
            start: active.at,
            sleep: true,
        });
        Ok(active)
    }
    /// Reconnect the active channels before latching sleep energy.
    pub async fn resume<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
    ) -> Result<Interval> {
        self.check(p)?;
        let Some(w @ Window { sleep: true, .. }) = self.window else {
            return Err(Invalid::State.into());
        };
        self.window = None;
        self.plan.route(p, b, h, false).await?;
        let interval = self.capture(p, b, h, w).await?;
        self.window = Some(Window {
            start: interval.at,
            sleep: false,
        });
        Ok(interval)
    }
    async fn capture<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut Controller,
        b: &mut B,
        h: &H,
        w: Window,
    ) -> Result<Interval> {
        let rate = self.plan.meter.internal;
        let begin = h.now();
        let at = p.trigger_snapshot(b, h, rate.acquisition()).await?;
        let elapsed = at - w.start;
        if at < begin || begin < w.start || elapsed > self.plan.max_interval() {
            return Err(Fault::Interval.into());
        }
        let sample = p.read_snapshot(b, h).await?;
        let frequency = Frequency::estimate(rate, sample.count, elapsed, at - begin);
        let energy_uj = self.commit(sample, frequency, w.sleep)?;
        Ok(Interval {
            at,
            samples: sample.count,
            frequency,
            energy_uj,
        })
    }
    fn commit(
        &mut self,
        sample: Accumulated,
        rate: Frequency,
        sleep: bool,
    ) -> Result<[u64; CHANNELS]> {
        let mut totals = self.totals;
        let mut result = [0; CHANNELS];
        for (i, energy) in result.iter_mut().enumerate() {
            if sleep && self.plan.sleep_mask & (1 << i) != 0 {
                continue;
            }
            if sample.count == 0 && sample.sum[i] != 0 && self.plan.scale[i] != Resolution::OFF {
                return Err(Fault::Interval.into());
            }
            *energy = self.plan.scale[i]
                .energy_uj(sample.sum[i], rate)
                .ok_or(Fault::Interval)?;
            totals[i] = totals[i].checked_add(*energy).ok_or(Fault::Interval)?;
        }
        self.totals = totals;
        Ok(result)
    }
}
