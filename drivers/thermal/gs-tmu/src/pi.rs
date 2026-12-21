//! Host PI power allocation and the corresponding ACPM controls.
//! Linux gs_tmu_v3.c, reset_pi_params, pi_calculate, gs_pi_thermal.
use crate::{Invalid, Result, Zone, governor::Parameter};
use hw::{Diag, Sleep};
use ipc::Rpc;
const SCALE: i64 = 1024;
const MAX_GAIN: u32 = i32::MAX as u32 / 1024;

/// PI parameters in the TMU's input units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    /// Proportional gain above target, whole units.
    pub over: u32,
    /// Proportional gain below target, whole units.
    pub under: u32,
    /// Positive integral gain, whole units.
    pub integral: u32,
    /// Integral limit word, Q10 as stored in Linux gs_pi_param.
    pub max_q10: u32,
    /// Integrate only below this error in degrees Celsius.
    pub cutoff: i32,
    /// Sustainable power in mW.
    pub sustainable: u32,
}

impl Gains {
    /// Reject gains that cannot be represented as signed Q10.
    pub const fn validate(self) -> Result<()> {
        if self.over > MAX_GAIN
            || self.under > MAX_GAIN
            || self.integral == 0
            || self.integral > MAX_GAIN
            || self.max_q10 > i32::MAX as u32
        {
            return Err(crate::Error::Invalid(Invalid::Governor));
        }
        Ok(())
    }
}

/// Optional early throttling in firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Early {
    /// Offset from the control temperature.
    pub offset: u32,
    /// Early proportional gain.
    pub gain: i32,
}

/// Power available to the cooling device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Budget {
    /// Maximum allowed power in mW.
    pub mw: u32,
    /// Use the active polling period.
    pub active: bool,
}

/// State for a host-managed thermal zone. Give the loop to only one
/// worker. Disable firmware PI on this zone while the host owns it.
pub struct Pi {
    gains: Gains,
    // Linux keeps the error integral in Q10 and performs integer
    // division when entering saturation. Retain this quantization.
    accumulated: i64,
}
impl Pi {
    /// Load coefficients and start at the upper integral bound.
    pub fn new(gains: Gains) -> Result<Self> {
        gains.validate()?;
        let mut pi = Self {
            gains,
            accumulated: 0,
        };
        pi.reset();
        Ok(pi)
    }
    /// Reset for a disabled zone, a suspend or a new control period.
    pub fn reset(&mut self) {
        self.accumulated = i64::from(self.gains.max_q10) * SCALE / i64::from(self.gains.integral);
    }
    /// One sample. Supply temperatures in millidegrees Celsius and
    /// maximum power in mW. A disabled zone or a sample below the
    /// switch-on threshold releases the limit and resets the integral.
    #[inline]
    pub fn update(
        &mut self,
        enabled: bool,
        temperature: i32,
        switch: Option<i32>,
        target: i32,
        maximum: u32,
    ) -> Budget {
        if !enabled || switch.is_some_and(|s| temperature < s) {
            self.reset();
            return Budget {
                mw: maximum,
                active: false,
            };
        }
        let g = self.gains;
        let error = (i64::from(target) - i64::from(temperature)) / 1000;
        let delta = error * SCALE;
        let p = i64::from(if error < 0 { g.over } else { g.under }) * delta;
        let ki = i64::from(g.integral);
        let mut i = ki * self.accumulated;
        // Keep ki * accumulated in [-sustainable, max_q10] * SCALE.
        // The widest intermediate is gain * 4294967 * 1024.
        if error < i64::from(g.cutoff) {
            let next = i + ki * delta;
            let high = i64::from(g.max_q10) * SCALE;
            let low = -i64::from(g.sustainable) * SCALE;
            i = next.clamp(low, high);
            if next > high || next <= low {
                self.accumulated = i / ki;
            } else {
                self.accumulated += delta;
            }
        }
        let mw = (i64::from(g.sustainable) + ((p + i) >> 10))
            .clamp(0, i64::from(maximum))
            .cast_unsigned() as u32;
        Budget { mw, active: true }
    }
}

/// ACPM GOV_SELECT bits from gs_tmu_v3.h.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Selection {
    /// Stepwise governor.
    pub stepwise: bool,
    /// Firmware PI loop and optional early throttling.
    pub pi: Option<(Gains, Option<Early>)>,
    /// Apply the temperature lookup table.
    pub temperature_table: bool,
    /// Apply the PID hard limit.
    pub hard_limit: bool,
}
impl Selection {
    /// Validate all parameters before the first write.
    pub fn bits(self) -> Result<u32> {
        let mut bits = u32::from(self.stepwise)
            | u32::from(self.temperature_table) << 2
            | u32::from(self.hard_limit) << 3;
        if let Some((gains, early)) = self.pi {
            gains.validate()?;
            bits |= 1 << 1;
            if let Some(e) = early {
                if e.offset > u32::MAX / 1024 || e.gain.checked_mul(1024).is_none() {
                    return Err(Invalid::Governor.into());
                }
                bits |= 1 << 4;
            }
        }
        Ok(bits)
    }
}

impl<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized> Zone<'_, B, H> {
    /// Program the ACPM PI gains before publishing the governor selection.
    /// Perform this on a quiescent zone. Repeat the complete sequence
    /// after a transport error or interruption.
    pub async fn select(&mut self, selection: Selection) -> Result<()> {
        let bits = selection.bits()?;
        if let Some((g, early)) = selection.pi {
            for (p, value) in [
                (Parameter::Over, g.over),
                (Parameter::Under, g.under),
                (Parameter::Integral, g.integral),
                (Parameter::Limit, g.max_q10 >> 10),
            ] {
                self.set_parameter(p, value).await?;
            }
            if let Some(e) = early {
                self.set_parameter(Parameter::EarlyOffset, e.offset).await?;
                self.set_parameter(Parameter::EarlyGain, e.gain.cast_unsigned())
                    .await?;
            }
        }
        self.set_parameter(Parameter::Selection, bits).await
    }
}
