//! Linux `drivers/regulator/rt6160-regulator.c` register constants,
//! `rt6160_set_mode`, `rt6160_set_suspend_voltage`, ramp table and
//! `rt6160_get_error_flags`.
use crate::Invalid;
use core::time::Duration;
use regulator::{Faults, LinearRange, ramp_time};

/// PWM mode and rising/falling voltage ramp rate.
pub const CNTL: u8 = 1;
/// Live regulator condition.
pub const STATUS: u8 = 2;
/// Part identification.
pub const DEVID: u8 = 3;
/// Voltage with the physical VSEL pin low.
pub const VSELL: u8 = 4;
/// Voltage with the physical VSEL pin high.
pub const VSELH: u8 = 5;
/// Vendor's nominal device ID. Linux reports the actual value.
pub const VENDOR_ID: u8 = 0xa8;
/// CNTL bit selecting forced PWM.
pub const FPWM: u8 = 1 << 3;
/// CNTL slew rate field.
pub const RAMP_MASK: u8 = 3;
/// Programmable bits of both VSEL registers.
pub const VSEL_MASK: u8 = 0x7f;
/// Output voltage map, in µV.
pub const VOLTAGES: LinearRange = LinearRange::new(2_025_000, 0, 127, 25_000);

/// A voltage guaranteed encodable in either VSEL register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Voltage(u8);
impl Voltage {
    /// Require an exact value.
    pub const fn exact(uv: u32) -> Result<Self, Invalid> {
        Self::within(uv, uv)
    }
    /// Pick the lowest encodable value inside the requested limits.
    pub const fn within(min_uv: u32, max_uv: u32) -> Result<Self, Invalid> {
        match VOLTAGES.map(min_uv, max_uv) {
            Some(v) => Ok(Self(v.selector as u8)),
            None => Err(Invalid::Voltage { min_uv, max_uv }),
        }
    }
    /// Decode a VSEL register, ignoring reserved bits.
    #[must_use]
    pub const fn decode(raw: u8) -> Self {
        Self(raw & VSEL_MASK)
    }
    /// Bits 6..0 of VSEL.
    #[must_use]
    pub const fn code(self) -> u8 {
        self.0
    }
    /// Output voltage in µV.
    #[must_use]
    pub const fn uv(self) -> u32 {
        VOLTAGES.min_uv + self.0 as u32 * VOLTAGES.step_uv
    }
}

/// CNTL ramp-rate encoding.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ramp {
    /// 1 mV per µs.
    Mv1 = 0,
    /// 2.5 mV per µs.
    Mv2_5 = 1,
    /// 5 mV per µs.
    Mv5 = 2,
    /// 10 mV per µs.
    Mv10 = 3,
}
impl Ramp {
    /// Decode CNTL.
    #[must_use]
    pub const fn decode(raw: u8) -> Self {
        match raw & RAMP_MASK {
            0 => Self::Mv1,
            1 => Self::Mv2_5,
            2 => Self::Mv5,
            _ => Self::Mv10,
        }
    }
    /// Slew rate in µV per µs.
    #[must_use]
    pub const fn uv_per_us(self) -> u32 {
        match self {
            Self::Mv1 => 1000,
            Self::Mv2_5 => 2500,
            Self::Mv5 => 5000,
            Self::Mv10 => 10000,
        }
    }
    /// Time for this voltage transition at the selected rate.
    #[must_use]
    pub const fn delay(self, from: Voltage, to: Voltage) -> Duration {
        match ramp_time(from.uv(), to.uv(), self.uv_per_us()) {
            Some(d) => d,
            None => Duration::ZERO,
        }
    }
}

/// Switching mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Allow automatic mode selection.
    Auto,
    /// Force PWM operation.
    ForcedPwm,
}

/// Logical voltage bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank {
    /// Normal operating voltage.
    Active,
    /// Alternate voltage chosen by the other VSEL level.
    Suspend,
}
impl Bank {
    /// Corresponding register for a given VSEL polarity.
    #[must_use]
    pub const fn register(self, active_low: bool) -> u8 {
        if matches!(self, Self::Active) == active_low {
            VSELL
        } else {
            VSELH
        }
    }
}

/// Programmable chip settings, independent of VSEL polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settings {
    /// Active-bank voltage.
    pub active: Voltage,
    /// Suspend-bank voltage.
    pub suspend: Voltage,
    /// Switching policy.
    pub mode: Mode,
    /// Voltage transition rate.
    pub ramp: Ramp,
}
impl Settings {
    /// Decode CNTL and both logical banks.
    #[must_use]
    pub const fn decode(control: u8, active: u8, suspend: u8) -> Self {
        Self {
            active: Voltage::decode(active),
            suspend: Voltage::decode(suspend),
            mode: if control & FPWM != 0 {
                Mode::ForcedPwm
            } else {
                Mode::Auto
            },
            ramp: Ramp::decode(control),
        }
    }
    /// Program the ramp first, then the alternate bank, then active.
    /// Each tuple is a register, writable mask and requested bits.
    #[inline]
    #[must_use]
    pub const fn fields(self, active_low: bool) -> [(u8, u8, u8); 3] {
        let pwm = if matches!(self.mode, Mode::ForcedPwm) {
            FPWM
        } else {
            0
        };
        [
            (CNTL, FPWM | RAMP_MASK, pwm | self.ramp as u8),
            (
                Bank::Suspend.register(active_low),
                VSEL_MASK,
                self.suspend.code(),
            ),
            (
                Bank::Active.register(active_low),
                VSEL_MASK,
                self.active.code(),
            ),
        ]
    }
}

/// Decoded status, retaining raw bits for diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// STATUS byte.
    pub raw: u8,
    /// Linux regulator error flags. Both thermal indications map to
    /// over-temperature and PGSTAT set maps to a fault.
    pub faults: Faults,
}
impl Status {
    /// Translate device status to the common regulator vocabulary.
    #[inline]
    #[must_use]
    pub const fn decode(raw: u8) -> Self {
        let mut f = Faults::NONE;
        if raw & 0x12 != 0 {
            f = f.with(Faults::OVER_TEMP);
        }
        if raw & 0x08 != 0 {
            f = f.with(Faults::UNDER_VOLTAGE);
        }
        if raw & 0x04 != 0 {
            f = f.with(Faults::OVER_CURRENT);
        }
        if raw & 0x01 != 0 {
            f = f.with(Faults::FAIL);
        }
        Self { raw, faults: f }
    }
}
