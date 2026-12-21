//! Paired connector NTCs. linux: oplus_get_usbtemp_volt,
//! oplus_get_usb_temp and oplus_usbtemp_monitor_main.
use super::{Cause, Side};
use crate::{Fault, Invalid, Result, io::adc as conversion};
use adc::{PullUp, Voltage, Window};
use core::{num::NonZeroU8, time::Duration};
use hw::{Diag, Instant, Sleep, time::ms, wait::delay};
use thermal::{Curve, Zones};
/// Measurement units for a monotonic NTC calibration.
#[derive(Clone, Copy, Debug)]
pub enum Scale {
    /// Voltage at the sensor in microvolts.
    Voltage,
    /// Derived sensor resistance in ohms.
    Resistance(PullUp),
}
impl Scale {
    fn input(self, uv: u32) -> Option<u32> {
        match self {
            Self::Voltage => Some(uv),
            Self::Resistance(bias) => bias.resistance(uv),
        }
    }
}
/// One individually calibrated ADC channel.
#[derive(Clone, Copy, Debug)]
pub struct Probe<'a, C> {
    /// Channel including calibration and gain.
    pub channel: C,
    /// Valid electrical interval excluding shorts and open circuits.
    pub valid: Window,
    /// Units of the NTC table.
    pub scale: Scale,
    /// Descending raw value and increasing millidegrees.
    pub curve: Curve<'a>,
}
impl<C> Probe<'_, C> {
    fn valid(&self, hot: i32, cool: i32) -> bool {
        let (low, high) = self.valid.limits();
        let Some(lo) = self.scale.input(low) else {
            return false;
        };
        let Some(hi) = self.scale.input(high) else {
            return false;
        };
        lo > 0
            && hi > lo
            && self.curve.threshold(hot).is_ok_and(|v| v >= lo)
            && self.curve.threshold(cool).is_ok_and(|v| v <= hi)
    }
    /// Reject electrical faults before interpolating a reading.
    pub fn temperature(&self, uv: u32) -> Option<i32> {
        if !self.valid.contains(uv) {
            return None;
        }
        let raw = self.scale.input(uv)?;
        Some(self.curve.temperature(raw))
    }
}
/// Optional rate-of-rise gate relative to an independent battery sensor.
#[derive(Clone, Copy, Debug)]
pub struct Rise {
    /// Maximum age of a comparison sample.
    pub window: Duration,
    /// Minimum temperature increase in millidegrees.
    pub increase: u32,
    /// Minimum excess over the latest battery temperature in millidegrees.
    pub above_pack: u32,
}
/// Safety thresholds in millidegrees Celsius, supplied by the host.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Absolute cutoff.
    pub hot: i32,
    /// Highest reading at which both probes may be released.
    pub cool: i32,
    /// Optional transient guard.
    pub rise: Option<Rise>,
}
/// Fresh samples and confirmation timing.
#[derive(Clone, Copy, Debug)]
pub struct Sampling {
    /// ADC readings per probe and observation.
    pub samples: NonZeroU8,
    /// Consecutive observations of the same abnormal condition.
    pub confirmations: NonZeroU8,
    /// Dwell before a repeated observation.
    pub interval: Duration,
}
impl Sampling {
    /// linux: oplus_usbtemp_monitor_main, retry_cnt and RETRY_CNT_DELAY.
    pub const LINUX: Self = Self {
        samples: NonZeroU8::MIN,
        confirmations: NonZeroU8::new(3).unwrap(),
        interval: ms(5),
    };
}
/// Latest coherent pair. The first and second entries correspond to
/// the probes supplied to [`Monitor::new`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Completion time of the pair.
    pub at: Instant,
    /// Mean ADC values.
    pub uv: [u32; 2],
    /// Converted temperatures in millidegrees Celsius.
    pub mc: [i32; 2],
}
impl Reading {
    fn observed(self, limits: Limits, baseline: Option<Self>, pack: i32) -> u8 {
        let mut flags = 0;
        for i in 0..2 {
            if self.mc[i] >= limits.hot {
                flags |= 1 << i;
            }
            if let (Some(r), Some(prev)) = (limits.rise, baseline)
                && hotter(self.mc[i], prev.mc[i], r.increase)
                && hotter(self.mc[i], pack, r.above_pack)
            {
                flags |= 4 << i;
            }
        }
        flags
    }
}
pub(crate) const fn hotter(now: i32, before: i32, delta: u32) -> bool {
    now > before && now.abs_diff(before) >= delta
}
fn cause(mask: u8) -> Option<Cause> {
    match mask.trailing_zeros() {
        0 => Some(Cause::Hot(Side::First)),
        1 => Some(Cause::Hot(Side::Second)),
        2 => Some(Cause::Rise(Side::First)),
        3 => Some(Cause::Rise(Side::Second)),
        _ => None,
    }
}
/// Connector calibration, transient history and coherent cached zones.
/// Sample on the host's monitoring cadence and invalidate on power loss.
pub struct Monitor<'a, C> {
    probes: [Probe<'a, C>; 2],
    limits: Limits,
    sampling: Sampling,
    baseline: Option<Reading>,
    last: Option<Reading>,
}
impl<'a, C: Copy> Monitor<'a, C> {
    /// Check the threshold order, both calibration ranges and optional
    /// transient limits before taking ownership.
    pub fn new(probes: [Probe<'a, C>; 2], limits: Limits, sampling: Sampling) -> Result<Self> {
        if limits.hot <= limits.cool
            || limits
                .rise
                .is_some_and(|r| r.increase == 0 || r.window.is_zero())
            || probes.iter().any(|p| !p.valid(limits.hot, limits.cool))
        {
            return Err(Invalid::Range.into());
        }
        Ok(Self {
            probes,
            limits,
            sampling,
            baseline: None,
            last: None,
        })
    }
    /// Latest complete sample, including either side of a thermal trip.
    pub const fn reading(&self) -> Option<Reading> {
        self.last
    }
    /// Discard both the cache and comparison history.
    pub fn invalidate(&mut self) {
        self.last = None;
        self.baseline = None;
    }
    async fn read<B: ?Sized, H: Sleep + Diag + ?Sized, A: Voltage<B, Channel = C> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
    ) -> Result<Reading> {
        self.last = None;
        let mut mc = [0; 2];
        let mut uv = [0; 2];
        for (i, p) in self.probes.iter().enumerate() {
            let side = if i == 0 { Side::First } else { Side::Second };
            let s = adc::measure(adc, b, h, p.channel, self.sampling.samples)
                .await
                .map_err(conversion)?;
            if !p.valid.accepts(s) {
                return Err(Fault::Thermistor(side).into());
            }
            uv[i] = s.mean;
            mc[i] = p.temperature(s.mean).ok_or(Fault::Thermistor(side))?;
        }
        let reading = Reading {
            at: h.now(),
            uv,
            mc,
        };
        self.last = Some(reading);
        Ok(reading)
    }
    pub(super) async fn assess<
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
        A: Voltage<B, Channel = C> + ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        pack: i32,
    ) -> Result<Option<Cause>> {
        let first = self.read(b, h, adc).await?;
        let baseline = self.baseline.filter(|v| {
            self.limits
                .rise
                .is_some_and(|r| first.at.since(v.at) <= r.window)
        });
        if baseline.is_none() {
            self.baseline = Some(first);
        }
        let mut mask = first.observed(self.limits, baseline, pack);
        for _ in 1..self.sampling.confirmations.get() {
            if mask == 0 {
                break;
            }
            delay(h, self.sampling.interval).await;
            let current = self.read(b, h, adc).await?;
            mask &= current.observed(self.limits, baseline, pack);
        }
        Ok(cause(mask))
    }
    pub(super) async fn cool<
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
        A: Voltage<B, Channel = C> + ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
    ) -> Result<()> {
        self.baseline = None;
        for i in 0..self.sampling.confirmations.get() {
            if i != 0 {
                delay(h, self.sampling.interval).await;
            }
            let r = self.read(b, h, adc).await?;
            if r.mc.iter().any(|temp| *temp > self.limits.cool) {
                return Err(Fault::Cooling.into());
            }
        }
        Ok(())
    }
}
impl<C> Zones for Monitor<'_, C> {
    type Id = Side;
    fn cached_temperature(&self, id: Side) -> Option<i32> {
        let r = self.last?;
        Some(
            r.mc[match id {
                Side::First => 0,
                Side::Second => 1,
            }],
        )
    }
}
