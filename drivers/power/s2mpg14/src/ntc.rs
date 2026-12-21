//! S2MPG15 thermistor inputs. Linux s2mpg15_spmic_thermal.c.
//! Share the meter reset with ODPM and restore the selected high
//! accumulation bits after enabling sensors.
use crate::error::bus;
use crate::{Controller, Error, Fault, Invalid, Result, Unsupported, bank::METER};
use crate::{State, Wait, ctrl::field};
use hw::lifecycle::enter;
use hw::wait::Paced;
use hw::{Diag, Sleep};
use i2c::I2c;
use thermal::{Curve, Rounding};
mod monitor;
mod watch;
pub use monitor::{Entry, Monitor, Reading};
pub use watch::{Delivery, Watch};
const CTRL1: u8 = 8;
const ENABLE: u8 = 10;
const CONTROL: u8 = 12;
const COEFF: u8 = 0x29;
const HIGH: u8 = 0x3d;
const FAULT: u8 = 0x45;
const LOW: u8 = 0x4d;
const DATA: u8 = 0xd4;
/// Re-enable after an ordinary reset, or unwind a partial NTC change.
#[derive(Clone, Copy)]
pub(crate) enum Recovery {
    Meter,
    Inputs(Saved),
}
/// Shared fields overwritten while the NTC sequencer resets ODPM.
#[derive(Clone, Copy)]
pub(crate) struct Saved {
    accumulation: u8,
    sampling: u8,
    coefficients: [u8; 8],
}
impl Saved {
    async fn capture<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(b: &mut B, h: &H) -> Result<Self> {
        let accumulation = METER.read_reg8(b, h, CONTROL).await.map_err(bus)? & 15;
        let sampling = METER.read_reg8(b, h, CTRL1).await.map_err(bus)? & 0xe1;
        let mut coefficients = [0; 8];
        METER
            .write_read(b, h, &[COEFF], &mut coefficients)
            .await
            .map_err(bus)?;
        Ok(Self {
            accumulation,
            sampling,
            coefficients,
        })
    }
    async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        enabled: u8,
    ) -> Result<()> {
        let current = Self::capture(b, h).await?;
        for (reg, mismatch) in [
            (CONTROL, current.accumulation != self.accumulation),
            (CTRL1, current.sampling != self.sampling),
            (COEFF, current.coefficients != self.coefficients),
            (
                ENABLE,
                METER.read_reg8(b, h, ENABLE).await.map_err(bus)? != enabled,
            ),
        ] {
            if mismatch {
                return Err(Error::Device(Fault::Readback(reg)));
            }
        }
        Ok(())
    }
    async fn sampling<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        field(b, h, METER, CONTROL, 15, self.accumulation).await?;
        field(b, h, METER, CTRL1, 0xe1, self.sampling).await
    }
    async fn filters<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        enabled: u8,
    ) -> Result<()> {
        let mut bytes = [COEFF; 9];
        bytes[1..].copy_from_slice(&self.coefficients);
        METER.send(b, h, &bytes).await.map_err(bus)?;
        self.verify(b, h, enabled).await
    }
}

/// NTC sampling frequency in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Frequency {
    /// 0.15625 Hz.
    Hz0_15625,
    /// 0.3125 Hz.
    Hz0_3125,
    /// 0.625 Hz.
    Hz0_625,
    /// 1.25 Hz.
    Hz1_25,
    /// 2.5 Hz.
    Hz2_5,
    /// 5 Hz.
    Hz5,
    /// 10 Hz.
    Hz10,
}

/// Meter thermistor setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thermistors {
    /// Channel bitmap.
    pub enabled: u8,
    /// Sampling rate.
    pub rate: Frequency,
    /// LPF coefficients, 0x80 bypasses filtering.
    pub coefficients: [u8; 8],
}

/// NTC warning and thermal fault thresholds in millidegrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trips {
    /// Cold warning.
    pub low: i32,
    /// Hot warning.
    pub high: i32,
    /// Thermal fault.
    pub fault: i32,
}

/// S2MPG15 compares the most significant eight bits of the ADC code.
fn code(curve: Curve<'_>, temp: i32) -> Result<u8> {
    let raw = curve
        .threshold_rounded(temp, Rounding::Hotter)
        .map_err(|_| Invalid::Trip)?;
    u8::try_from(raw >> 4).map_err(|_| Invalid::Trip.into())
}

/// Encode cold and hot warnings. The PMIC has no individual disable
/// bits here. An absent edge uses its calibration endpoint. Reject
/// explicit edges outside calibration and windows collapsed by rounding.
/// linux: s2mpg15_spmic_thermal_set_trips.
pub fn warning_codes(curve: Curve<'_>, window: thermal::Window) -> Result<[u8; 2]> {
    let [low, high] = comparators(curve, window)?;
    if low <= high {
        return Err(Invalid::Trip.into());
    }
    Ok([low, high])
}

fn comparators(curve: Curve<'_>, window: thermal::Window) -> Result<[u8; 2]> {
    Ok([
        code(
            curve,
            window.low.unwrap_or_else(|| curve.temperature(u32::MAX)),
        )?,
        code(curve, window.high.unwrap_or_else(|| curve.temperature(0)))?,
    ])
}

impl Trips {
    /// Validate both comparators and the fault threshold before writing.
    pub fn codes(self, curve: Curve<'_>) -> Result<[u8; 3]> {
        let [low, high] = warning_codes(
            curve,
            thermal::Window {
                low: Some(self.low),
                high: Some(self.high),
            },
        )?;
        let fault = code(curve, self.fault)?;
        if high < fault || self.high > self.fault {
            return Err(Invalid::Trip.into());
        }
        Ok([low, high, fault])
    }
}

// NTC codes fall with temperature. Move the hot warning first when
// the new cold threshold would cross the current hot threshold.
pub(crate) fn warning_order(old_high: u8, [low, high]: [u8; 2]) -> [(u8, u8); 2] {
    if low <= old_high {
        [(HIGH, high), (LOW, low)]
    } else {
        [(LOW, low), (HIGH, high)]
    }
}
async fn raw<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    index: u8,
) -> Result<u16> {
    Ok(METER
        .read_reg16_le(b, h, DATA + index * 2)
        .await
        .map_err(bus)?
        & 0x0fff)
}

impl Controller {
    fn ntc(&self, index: u8) -> Result<()> {
        self.running()?;
        if self.chip().main() {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        if index >= 8 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        Ok(())
    }
    /// Enable thermistors around the required meter soft reset. This
    /// loses the current accumulator interval. On failure, leave the
    /// thermistors off and restore the shared meter fields. If cancelled,
    /// finish with [`Self::recover_ntc`], [`Self::stop`] or [`Self::start`].
    pub async fn configure_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Thermistors,
    ) -> Result<()> {
        self.ntc(0)?;
        self.change_ntc(b, h, Some(cfg)).await
    }

    /// Reset the meter and discard its partial interval. On S2MPG15
    /// bypass active thermistor filters and let each sensor refill
    /// before restoring them. After cancellation, quiesce the bus and
    /// finish with [`Self::recover_ntc`], stop or reinitialization.
    /// linux: odpm_meter_sw_reset.
    pub async fn reset_meter<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        self.change_ntc(b, h, None).await
    }

    async fn change_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Option<Thermistors>,
    ) -> Result<()> {
        if !self.chip().main() && !self.timeouts().ntc_ready.is_paced() {
            return Err(Invalid::Sample.into());
        }
        // Serialize this sequencer with any interrupted output ramp.
        self.settle(h).await;
        let active = if cfg.is_none() && !self.chip().main() {
            METER.read_reg8(b, h, ENABLE).await.map_err(bus)?
        } else {
            0
        };
        let recovery = if cfg.is_none() && active == 0 {
            Recovery::Meter
        } else {
            Recovery::Inputs(Saved::capture(b, h).await?)
        };
        self.meter_recovery = Some(recovery);
        enter(h, &mut self.state, State::Thermistors);
        let result = match (recovery, cfg) {
            (Recovery::Meter, _) => self.pulse_meter(b, h).await,
            (Recovery::Inputs(saved), Some(cfg)) => {
                self.begin_ntc(b, h, cfg, saved.accumulation).await
            }
            (Recovery::Inputs(saved), None) => self.restart_ntc(b, h, active, saved).await,
        };
        if result.is_ok() {
            self.meter_recovery = None;
            enter(h, &mut self.state, State::Running);
        } else if result != Err(Error::Gone) {
            self.recover_ntc(b, h).await?;
        }
        result
    }
    /// Disable the unfinished channel set and restore the ODPM accumulator
    /// selection, meter enable, sample rate and filters after cancellation.
    /// A meter-only reset instead finishes the required enable. Retry
    /// after adapter recovery if a transfer fails. Lost replies require
    /// the full delay after the bus is quiescent. A meter reset discards
    /// accumulated samples.
    pub async fn recover_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let Some(recovery) = self.meter_recovery else {
            return Ok(());
        };
        self.settle(h).await;
        match recovery {
            Recovery::Inputs(saved) => {
                self.channels(b, h, 0, self.timeouts().ntc_step).await?;
                saved.sampling(b, h).await?;
                saved.filters(b, h, 0).await?;
            }
            Recovery::Meter => field(b, h, METER, CTRL1, 1, 1).await?,
        }
        self.meter_recovery = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn channels<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u8,
        wait: core::time::Duration,
    ) -> Result<()> {
        self.settle.arm(wait);
        METER.write_reg8(b, h, ENABLE, enabled).await.map_err(bus)?;
        self.settle(h).await;
        if METER.read_reg8(b, h, ENABLE).await.map_err(bus)? != enabled {
            return Err(Fault::Readback(ENABLE).into());
        }
        Ok(())
    }
    async fn bypass<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut data = [0x80; 9];
        data[0] = COEFF;
        self.settle.arm(self.timeouts().ntc_step);
        METER.send(b, h, &data).await.map_err(bus)?;
        self.settle(h).await;
        METER
            .write_read(b, h, &[COEFF], &mut data[1..])
            .await
            .map_err(bus)?;
        if data[1..] != [0x80; 8] {
            return Err(Fault::Readback(COEFF).into());
        }
        Ok(())
    }
    async fn restart_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u8,
        mut saved: Saved,
    ) -> Result<()> {
        self.bypass(b, h).await?;
        self.pulse_meter(b, h).await?;
        self.wait_ntc(b, h, enabled).await?;
        saved.sampling |= 1;
        saved.filters(b, h, enabled).await
    }
    async fn begin_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Thermistors,
        saved: u8,
    ) -> Result<()> {
        self.bypass(b, h).await?;
        self.channels(b, h, 0, self.timeouts().ntc_step).await?;
        self.settle.arm(self.timeouts().ntc_step);
        METER.write_reg8(b, h, CONTROL, 0x4f).await.map_err(bus)?;
        self.settle(h).await;
        self.channels(b, h, cfg.enabled, self.timeouts().ntc_enable)
            .await?;
        let next = Saved {
            accumulation: saved,
            sampling: ((cfg.rate as u8 + 1) << 5) | 1,
            coefficients: cfg.coefficients,
        };
        // Resume ODPM before waiting. The bypassed LPFs need a real
        // conversion as their initial value. A zero ADC code is busy.
        next.sampling(b, h).await?;
        self.wait_ntc(b, h, cfg.enabled).await?;
        next.filters(b, h, cfg.enabled).await
    }
    async fn wait_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mut pending: u8,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Thermistors, self.timeouts().ntc_ready);
        loop {
            for index in 0..8 {
                let bit = 1 << index;
                if pending & bit != 0 && raw(b, h, index).await? != 0 {
                    pending &= !bit;
                }
            }
            if pending == 0 {
                poll.ready(());
                return Ok(());
            }
            poll.not_yet(pending).await?;
        }
    }
    /// Read the filtered 12-bit thermistor code. Zero means the first
    /// conversion has yet to finish.
    pub async fn ntc_code<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        index: u8,
    ) -> Result<u16> {
        self.ntc(index)?;
        if METER.read_reg8(b, h, ENABLE).await.map_err(bus)? & (1 << index) == 0 {
            return Err(Invalid::Channel.into());
        }
        let code = raw(b, h, index).await?;
        if code == 0 {
            return Err(Error::Device(Fault::Sample));
        }
        Ok(code)
    }
    /// Convert to millidegrees Celsius using the sensor calibration.
    pub async fn temperature<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        index: u8,
        curve: Curve<'_>,
    ) -> Result<i32> {
        Ok(curve.temperature_rounded(
            u32::from(self.ntc_code(b, h, index).await?),
            Rounding::Hotter,
        ))
    }
    async fn warnings<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        index: u8,
        codes: [u8; 2],
    ) -> Result<()> {
        let old_high = METER.read_reg8(b, h, HIGH + index).await.map_err(bus)?;
        for (reg, val) in warning_order(old_high, codes) {
            field(b, h, METER, reg + index, u8::MAX, val).await?;
        }
        Ok(())
    }
    /// Update the warning comparators without changing the independent
    /// hot fault. Keep the parent masked while rearming. Recover the bus
    /// and repeat the pair after interruption, then service pending events.
    /// linux: s2mpg15_spmic_thermal_set_trips.
    pub async fn ntc_warnings<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        curve: Curve<'_>,
        window: thermal::Window,
    ) -> Result<()> {
        self.ntc(index)?;
        Self::warnings(b, h, index, warning_codes(curve, window)?).await
    }

    /// Program a calibrated hot fault in millidegrees Celsius. Call only
    /// for sensors with a designated hardware limit. This leaves the
    /// warning window in place. Repeat after transport recovery.
    /// linux: s2mpg15_spmic_thermal_set_hot_trip.
    pub async fn ntc_fault<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        curve: Curve<'_>,
        temp: i32,
    ) -> Result<()> {
        self.ntc(index)?;
        field(b, h, METER, FAULT + index, u8::MAX, code(curve, temp)?).await
    }

    /// Program calibrated cold and hot warnings and the hot fault trip.
    /// Repeat the full set after a bus error or cancellation.
    pub async fn trips<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        curve: Curve<'_>,
        trips: Trips,
    ) -> Result<()> {
        self.ntc(index)?;
        let [low, high, fault] = trips.codes(curve)?;
        Self::warnings(b, h, index, [low, high]).await?;
        field(b, h, METER, FAULT + index, u8::MAX, fault).await
    }
}

/// One calibrated NTC channel on a configured secondary PMIC.
pub struct Thermometer<'a> {
    /// Controller with the NTC channel enabled.
    pub pmic: &'a Controller,
    /// Zero-based sensor number.
    pub index: u8,
    /// Calibration in raw ADC units.
    pub curve: Curve<'a>,
}
impl<B: I2c + ?Sized> thermal::Sensor<B> for Thermometer<'_> {
    type Error = Error;
    async fn temperature<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<i32> {
        self.pmic.temperature(b, h, self.index, self.curve).await
    }
}
