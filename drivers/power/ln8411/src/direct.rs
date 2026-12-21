//! Direct charge using a programmable wired or wireless supply.
//!
//! LN8411 has no programmable CC or CV loop. Limits below are input
//! limits. Translate pack limits and source capabilities before use.
//! Apply each returned set point, wait for settling, then sample again.
//! Set points are always rounded *down* to the negotiated grid.
use crate::{Error, Fault, Invalid, Ratio, Result, Sample, Source};
use core::time::Duration;
use hw::time::ms;
/// Negotiated limits, including any cable, platform and thermal caps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supply {
    /// Physical path.
    pub source: Source,
    /// Minimum programmable voltage in microvolts.
    pub min_uv: u32,
    /// Maximum programmable voltage in microvolts.
    pub max_uv: u32,
    /// Maximum current in microamps.
    pub max_ua: u32,
    /// Maximum input power in microwatts.
    pub max_uw: u32,
}

/// Charging policy for one ratio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    /// Conversion ratio.
    pub ratio: Ratio,
    /// Constant-voltage set point in microvolts.
    pub float_uv: u32,
    /// Desired bus current in microamps.
    pub input_ua: u32,
    /// End-of-charge bus current in microamps.
    pub topoff_ua: u32,
}

/// Command for a programmable supply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Output voltage in microvolts.
    pub uv: u32,
    /// Input current ceiling in microamps.
    pub ua: u32,
}

/// Software regulation state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Initial 40 mV steps.
    Ramp,
    /// Track requested input current.
    ConstantCurrent,
    /// Hold near the float voltage.
    ConstantVoltage,
    /// End of charge.
    Done,
}

/// Result of one control tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Regulation state after the tick.
    pub phase: Phase,
    /// Next supply setting, ignored when done.
    pub request: Request,
    /// Recommended delay until the next sample.
    pub after: Duration,
}

/// One direct charge session. Supply limits are immutable until the
/// source contract is torn down.
#[derive(Clone, Copy, Debug)]
pub struct Loop {
    supply: Supply,
    target: Target,
    request: Request,
    phase: Phase,
    reducing: bool,
}
const fn floor(value: u32, step: u32) -> u32 {
    value / step * step
}
pub(crate) fn lower(uv: u32, min: u32) -> Option<u32> {
    uv.checked_sub(Source::Wireless.step())
        .filter(|v| *v >= min)
}
impl Supply {
    fn current(self, uv: u32) -> u32 {
        let limited = u64::from(self.max_uw) * 1_000_000 / u64::from(uv);
        let ua = limited.min(u64::from(self.max_ua)) as u32;
        match self.source {
            Source::Usb => floor(ua, 50_000),
            Source::Wireless => floor(ua, 1_000),
        }
    }
    fn min_ua(self) -> u32 {
        match self.source {
            Source::Usb => 1_000_000,
            Source::Wireless => 150_000,
        }
    }
    fn validate(self, t: Target) -> Result<()> {
        if self.min_uv == 0
            || self.min_uv > self.max_uv
            || self.max_uv >= t.ratio.ovp_uv()
            || self.max_ua == 0
            || self.max_uw == 0
        {
            return Err(Error::Invalid(Invalid::Supply));
        }
        if t.float_uv <= 3_000_000
            || t.float_uv > 4_700_000
            || t.topoff_ua == 0
            || t.topoff_ua >= t.input_ua
            || t.input_ua > self.max_ua
            || t.input_ua < 150_000
            || t.input_ua >= t.ratio.ocp_ua()
        {
            return Err(Error::Invalid(Invalid::Target));
        }
        Ok(())
    }
    fn request(self, uv: u32, t: Target) -> Result<Request> {
        let uv = floor(uv.min(self.max_uv), self.source.step());
        if uv < self.min_uv {
            return Err(Error::Device(Fault::Limit));
        }
        // PPS allows some current headroom for voltage regulation. The
        // receiver uses voltage regulation and a fixed current ceiling.
        let goal = match self.source {
            Source::Usb => floor(
                (t.input_ua + 200_000)
                    .max(self.min_ua())
                    .min(t.ratio.ocp_ua() - 1),
                50_000,
            ),
            Source::Wireless => floor(t.input_ua, 1_000),
        };
        let ua = self.current(uv).min(goal);
        if ua < self.min_ua() || ua <= t.topoff_ua {
            return Err(Error::Device(Fault::Limit));
        }
        Ok(Request { uv, ua })
    }
}
impl Loop {
    /// Validate the full source envelope and compute preset voltage.
    pub fn new(supply: Supply, target: Target, vbat_uv: u32) -> Result<Self> {
        supply.validate(target)?;
        if vbat_uv < 3_000_000 || vbat_uv >= target.float_uv {
            return Err(Error::Device(Fault::Battery));
        }
        let base = vbat_uv * target.ratio.factor();
        let request = supply.request(base + 500_000, target)?;
        if request.uv <= base {
            return Err(Error::Device(Fault::Limit));
        }
        Ok(Self {
            supply,
            target,
            phase: Phase::Ramp,
            reducing: false,
            request,
        })
    }
    /// Last requested supply settings.
    pub const fn request(&self) -> Request {
        self.request
    }
    /// Current phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Confirm battery and bus windows against the negotiated contract.
    pub(crate) fn check(&self, s: Sample) -> Result<()> {
        if s.vbat_uv < 3_000_000 || s.vbat_uv > self.target.float_uv + 25_000 {
            return Err(Error::Device(Fault::Battery));
        }
        if s.vbus_uv < self.supply.min_uv
            || s.vbus_uv > self.supply.max_uv
            || s.vbus_uv < s.vbat_uv * self.target.ratio.factor()
        {
            return Err(Error::Device(Fault::Voltage));
        }
        if s.ibus_ua >= self.target.ratio.ocp_ua() {
            return Err(Error::Device(Fault::Limit));
        }
        Ok(())
    }
    /// Lower wireless VOUT one 40 mV step while remaining above the
    /// measured pack times the ratio and above the permitted floor.
    /// linux: ln8411_wlc_ramp_down_vout.
    pub(crate) fn reduce(&mut self, s: Sample, floor_uv: u32) -> Result<Option<Request>> {
        self.check(s)?;
        self.reducing = true;
        if self.phase == Phase::Done || self.supply.source != Source::Wireless {
            return Ok(None);
        }
        let min = floor_uv
            .max(self.supply.min_uv)
            .max(s.vbat_uv * self.target.ratio.factor() + 1);
        if let Some(next) = lower(self.request.uv, min) {
            self.request.uv = next;
            return Ok(Some(self.request));
        }
        Ok(None)
    }
    /// Re-evaluate the load once after the source reached the last setting.
    /// A failed step leaves the loop unchanged. Stop the pump on errors.
    pub fn advance(&mut self, s: Sample) -> Result<Step> {
        if self.phase == Phase::Done || self.reducing {
            return Err(Error::Invalid(Invalid::State));
        }
        self.check(s)?;
        let t = self.target;
        let source = self.supply.source;
        let uv = self.request.uv;
        let current = t.input_ua.min(self.request.ua);
        let near_float = s.vbat_uv + 25_000 >= t.float_uv;
        let high = s.ibus_ua > current + 25_000;
        let low = s.ibus_ua.saturating_add(25_000) < current;
        let phase = if near_float && s.ibus_ua < t.topoff_ua {
            Phase::Done
        } else if near_float || self.phase == Phase::ConstantVoltage {
            Phase::ConstantVoltage
        } else if self.phase == Phase::Ramp && low {
            Phase::Ramp
        } else {
            Phase::ConstantCurrent
        };
        let next = if phase == Phase::Done {
            uv
        } else if high || s.vbat_uv > t.float_uv {
            uv.saturating_sub(source.step())
        } else if low && !near_float {
            uv + if phase == Phase::Ramp {
                40_000
            } else {
                source.step()
            }
        } else {
            uv
        };
        let request = self.supply.request(next, t)?;
        if request.uv <= s.vbat_uv * t.ratio.factor() && phase != Phase::Done {
            return Err(Error::Device(Fault::Limit));
        }
        let changed = request != self.request;
        let after = match phase {
            Phase::Done => Duration::ZERO,
            _ if changed => match source {
                Source::Usb => ms(250),
                Source::Wireless => ms(300),
            },
            Phase::ConstantVoltage => ms(2000),
            Phase::Ramp | Phase::ConstantCurrent => ms(5000),
        };
        self.phase = phase;
        self.request = request;
        Ok(Step {
            phase,
            request,
            after,
        })
    }
}
