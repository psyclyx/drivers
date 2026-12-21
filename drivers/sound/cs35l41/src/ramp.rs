//! CS35L41 two-part PCM attenuation ramp.
//!
//! linux: cs35l41_vol_ramp, cs35l41_vol_ramp0, cs35l41_need_auto_vol_ramp,
//! cs35l41_put_output_dev. The caller owns use-case selection and timing
//! policy. Durations here are minimum intervals between verified levels.

use crate::{
    Controller, Error, Invalid, Level, Result, State,
    ctrl::{check_protection, checked, live},
    regs::{AMP_DIG_VOL_CTRL, AMP_GAIN_CTRL, AMP_OUT_MUTE, PWR_CTRL2},
};
use cirrus_dsp::Transport;
use core::time::Duration;
use hw::{
    Diag, Sleep,
    time::{ms, us},
    wait::delay,
};

/// Acoustic use selected by the host for a shared transducer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Device {
    /// Near-ear receiver.
    Receiver,
    /// Loudspeaker.
    Speaker,
}

/// Should an automatic ramp accompany this use change? Pass zero elapsed
/// time for a live switch. Otherwise measure from the last power-down.
/// A zero timeout disables automatic ramps, 65535 means no expiry.
pub fn automatic(previous: Device, next: Device, elapsed: Duration, timeout_ms: u16) -> bool {
    previous == Device::Receiver
        && next == Device::Speaker
        && timeout_ms != 0
        && (timeout_ms == u16::MAX || elapsed < ms(u64::from(timeout_ms)))
}

/// Attenuation relative to the requested final volume. The two durations
/// are independent. A zero duration reaches that endpoint immediately.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramp {
    /// Initial attenuation in whole dB, 0 through 120.
    pub initial_db: u8,
    /// Knee attenuation in whole dB, 0 through 120.
    pub knee_db: u8,
    /// Time between starting volume and knee in milliseconds.
    pub knee_ms: u16,
    /// Additional time between knee and final volume in milliseconds.
    pub end_ms: u16,
}

impl Ramp {
    /// Validate a complete curve without changing the output. Both attenuated
    /// levels saturate at digital silence. Analogue gain stays constant.
    pub fn plan(self, target: Level) -> Result<Plan> {
        if self.initial_db > 120 || self.knee_db > 120 {
            return Err(Error::Invalid(Invalid::Ramp));
        }
        let end = target.mixer().ok_or(Error::Invalid(Invalid::Level))?;
        let start = end.saturating_sub(u16::from(self.initial_db) * 8);
        let knee = end.saturating_sub(u16::from(self.knee_db) * 8);
        Ok(Plan {
            gain: target.gain,
            first: Segment::new(start, knee, self.knee_ms),
            second: Segment::new(knee, end, self.end_ms),
        })
    }
}

#[derive(Debug, Clone, Copy)]
struct Segment {
    level: u16,
    target: u16,
    remaining: u32,
    interval: u32,
}
impl Segment {
    fn new(level: u16, target: u16, duration_ms: u16) -> Self {
        let remaining = u32::from(duration_ms) * 1000;
        let rise = u32::from(target.saturating_sub(level));
        let interval = remaining.checked_div(rise).unwrap_or(remaining);
        Self {
            level,
            target,
            remaining,
            interval,
        }
    }

    fn next(&mut self, gain: u8) -> Option<Step> {
        let previous = self.level;
        if previous == self.target && self.remaining == 0 {
            return None;
        }
        // Rising slopes use eighth-dB steps. Retain any fractional
        // remainder at the endpoint. Plateaus and descending segments
        // hold the starting level for the full requested interval.
        let (next, wait) = if self.interval != 0 && self.target.saturating_sub(previous) > 1 {
            (previous + 1, self.interval)
        } else {
            (self.target, self.remaining)
        };
        self.level = next;
        self.remaining -= wait;
        Some(Step {
            previous,
            next,
            gain,
            wait,
        })
    }
}

/// One transition. Fields remain private so a caller cannot skip the
/// amplifier checks by supplying a fabricated previous register value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    previous: u16,
    next: u16,
    gain: u8,
    wait: u32,
}
impl Step {
    /// Minimum interval after completing the preceding write.
    pub fn interval(self) -> Duration {
        us(u64::from(self.wait))
    }
    /// Expected current setting.
    pub fn previous(self) -> Level {
        setting(self.previous, self.gain)
    }
    /// Setting after this step.
    pub fn level(self) -> Level {
        setting(self.next, self.gain)
    }
}
fn setting(position: u16, gain: u8) -> Level {
    // Derived exclusively from a validated target by subtraction and
    // interpolation over closed subranges of its mixer positions.
    Level::from_mixer(position, gain).expect("validated mixer range")
}

/// Bounded, allocation-free curve. Use [`Self::current`] for the initial
/// playback level before consuming any steps.
#[derive(Debug, Clone)]
pub struct Plan {
    first: Segment,
    second: Segment,
    gain: u8,
}
impl Plan {
    /// Initial level or the last level returned by this iterator.
    pub fn current(&self) -> Level {
        setting(
            if self.first.level == self.first.target {
                self.second.level
            } else {
                self.first.level
            },
            self.gain,
        )
    }
    /// Final level.
    pub fn target(&self) -> Level {
        setting(self.second.target, self.gain)
    }
}
impl Iterator for Plan {
    type Item = Step;
    fn next(&mut self) -> Option<Step> {
        self.first
            .next(self.gain)
            .or_else(|| self.second.next(self.gain))
    }
}
impl core::iter::FusedIterator for Plan {}

impl Controller {
    /// Commit one scheduled ramp change. Wait [`Step::interval`] before
    /// calling. Use this API to service IRQs or other devices between
    /// steps. A muted, protected or changed path cannot be advanced.
    pub async fn ramp_step<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        step: Step,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settled()?;
        let (old, gain) = step
            .previous()
            .encode()
            .ok_or(Error::Invalid(Invalid::Level))?;
        let (next, _) = step
            .level()
            .encode()
            .ok_or(Error::Invalid(Invalid::Level))?;
        if live(io.read(h, PWR_CTRL2).await?)? & 1 == 0
            || live(io.read(h, AMP_OUT_MUTE).await?)? & 0x10 != 0
            || live(io.read(h, AMP_GAIN_CTRL).await?)? & 0x3e0 != gain
            || live(io.read(h, AMP_DIG_VOL_CTRL).await?)? & 0x3ff8 != old
        {
            return Err(Error::Invalid(Invalid::Ramp));
        }
        check_protection(io, h).await?;
        if next != old {
            checked(io, h, AMP_DIG_VOL_CTRL, 0x3ff8, next).await?;
        }
        Ok(())
    }
    /// Run all remaining steps in one worker. Apply [`Plan::current`]
    /// with [`Self::play`] or [`Self::volume`] before calling. The first
    /// error aborts the curve. This never clears mute or protection.
    /// After cancellation during a bus transfer, recover the bus and
    /// verify the output before any further unmuted playback.
    pub async fn ramp<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        plan: Plan,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        for step in plan {
            delay(h, step.interval()).await;
            self.ramp_step(io, h, step).await?;
        }
        Ok(())
    }
}
