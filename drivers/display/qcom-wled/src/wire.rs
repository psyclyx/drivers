//! WLED5 encoding and supply budget. linux: qcom-spmi-wled.c.
use crate::{Error, Invalid, Result, Unsupported};
use spmi::Peripheral;
/// External modulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// Static brightness.
    None,
    /// Panel CABC one.
    Cabc1,
    /// Panel CABC two.
    Cabc2,
    /// External PWM.
    External,
}

/// Modulator resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Width {
    /// Twelve bits.
    Bits12,
    /// Fifteen bits.
    Bits15,
}

impl Width {
    /// Largest programmable brightness.
    pub const fn max_level(self) -> u16 {
        match self {
            Self::Bits12 => 4095,
            Self::Bits15 => 32767,
        }
    }
    /// Enforce the minimum nonzero linear level.
    pub const fn level(self, n: u16) -> Option<u16> {
        let max = self.max_level();
        if n > max {
            None
        } else if n != 0 && n < max / 1000 {
            Some(max / 1000)
        } else {
            Some(n)
        }
    }
}
/// Brightness modulator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Modulator {
    /// Path A.
    A,
    /// Path B.
    B,
}

/// Flash output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Light {
    /// Pre-flash.
    Torch,
    /// Main flash.
    Flash,
}

/// One timed output limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// Maximum per-string current in multiples of 5 mA.
    pub ma: u8,
    /// Ramp step, 50 through 400 microseconds in steps of 50.
    pub step_us: u16,
    /// Hardware cutoff in milliseconds.
    pub timer_ms: u16,
}

impl Profile {
    /// Convert the hardware safety timer into a three-bit code.
    pub const fn timer(self) -> Option<u8> {
        match self.timer_ms {
            50 => Some(0),
            100 => Some(1),
            200 => Some(2),
            400 => Some(3),
            600 => Some(4),
            800 => Some(5),
            1000 => Some(6),
            1200 => Some(7),
            _ => None,
        }
    }
    fn validate(self) -> Result<()> {
        if self.ma == 0 || self.ma > 60 || !self.ma.is_multiple_of(5) {
            return Err(Error::Invalid(Invalid::Limit));
        }
        if !(50..=400).contains(&self.step_us)
            || !self.step_us.is_multiple_of(50)
            || self.timer().is_none()
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(())
    }
}
/// Electrical limits on the optional timed LED path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flash {
    /// Pre-flash output.
    pub torch: Profile,
    /// Main flash output.
    pub flash: Profile,
    /// Series LEDs per string.
    pub leds: u8,
}

impl Flash {
    /// Safety timer register, pre-flash in bits 6:4 and main flash in 2:0.
    pub fn timers(self) -> Result<u8> {
        let invalid = Error::Invalid(Invalid::Timing);
        Ok(self.torch.timer().ok_or(invalid)? << 4 | self.flash.timer().ok_or(invalid)?)
    }
    /// Select the limit for one output.
    pub const fn profile(self, light: Light) -> Profile {
        match light {
            Light::Torch => self.torch,
            Light::Flash => self.flash,
        }
    }
}
/// Panel-specific current limits and hardware configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Boost control page.
    pub control: Peripheral,
    /// Current sink page.
    pub sink: Peripheral,
    /// Enabled string bit mask, in bits 3 through 0.
    pub strings: u8,
    /// Modulation width.
    pub width: Width,
    /// Brightness modulator.
    pub path: Modulator,
    /// External modulation.
    pub source: Source,
    /// Overvoltage protection, 16 to 38.5 V in 1.5 V steps.
    pub ovp_mv: u16,
    /// Boost current, 525 to 1750 mA in 175 mA steps.
    pub boost_ma: u16,
    /// Per-string full scale, 2500 to 30000 microamps in 2500 steps.
    pub current_ua: u16,
    /// Switching frequency or preserve firmware.
    pub switch_khz: Option<u16>,
    /// Test strings on repeated overvoltage.
    pub auto_calibrate: bool,
    /// Number of OVP indications before string testing. Linux WLED5 uses three.
    pub ovp_events: u8,
    /// Converter and sample-and-hold delays.
    pub timeouts: crate::Timeouts,
    /// Optional timed outputs.
    pub flash: Option<Flash>,
}

impl Config {
    /// Validate all settings before I/O.
    pub fn validate(&self) -> Result<()> {
        if self.ovp_events == 0
            || self.control == self.sink
            || self.control.sid() != self.sink.sid()
            || !(1..=15).contains(&self.strings)
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        if self.source != Source::None && self.width != Width::Bits12 {
            return Err(Error::Unsupported(Unsupported::Cabc));
        }
        if !(16_000..=38_500).contains(&self.ovp_mv)
            || !(38_500 - self.ovp_mv).is_multiple_of(1500)
            || !(525..=1750).contains(&self.boost_ma)
            || !(self.boost_ma - 525).is_multiple_of(175)
            || !(2500..=30000).contains(&self.current_ua)
            || !self.current_ua.is_multiple_of(2500)
            || self.switch_khz.is_some_and(|k| frequency(k).is_none())
        {
            return Err(Error::Invalid(Invalid::Limit));
        }
        if let Some(f) = self.flash {
            if f.leds == 0 {
                return Err(Error::Invalid(Invalid::Config));
            }
            f.torch.validate()?;
            f.flash.validate()?;
        }
        Ok(())
    }
}
/// Switch divider code for an integer kHz request.
pub fn frequency(khz: u16) -> Option<u8> {
    (0..16).find(|&n| 9600 / (1 + u16::from(n)) == khz)
}
/// Hardware OVP debounce interval.
pub const fn debounce(timer: u8) -> u64 {
    [1, 2, 4, 8, 12, 16, 20, 24][(timer & 7) as usize]
}
/// Control page and interrupt snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// WLED status register.
    pub power: u8,
    /// Latched boost faults.
    pub fault: u8,
    /// Immediate interrupt lines.
    pub rt: u8,
}

impl Status {
    /// An OVP fault or pre-alarm.
    pub const fn ovp(self) -> bool {
        self.rt & 2 != 0 || self.fault & 0x12 != 0
    }
    /// Overcurrent or short circuit.
    pub const fn tripped(self) -> bool {
        self.fault & 5 != 0
    }
}
/// Supply reading before a timed flash.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Battery {
    /// Open-circuit battery voltage.
    pub ocv_mv: u16,
    /// Present discharge current.
    pub load_ma: u16,
    /// Battery resistance.
    pub resistance_mohm: u16,
}

impl TryFrom<charger::Battery> for Battery {
    type Error = Error;
    /// Convert a qualified gauge observation for the WLED model in
    /// `wled_get_max_avail_current`. Round voltage down, impedance and
    /// discharge load up. Never count charging current as extra capacity.
    fn try_from(value: charger::Battery) -> Result<Self> {
        let invalid = Error::Invalid(Invalid::Measurement);
        let ocv_mv = u16::try_from(value.ocv_uv / 1000).map_err(|_| invalid)?;
        let resistance_mohm =
            u16::try_from(value.resistance_uohm.div_ceil(1000)).map_err(|_| invalid)?;
        let discharge = value.load_ua.max(0).cast_unsigned();
        let load_ma = u16::try_from(discharge.div_ceil(1000)).map_err(|_| invalid)?;
        if ocv_mv == 0 || resistance_mohm == 0 {
            return Err(invalid);
        }
        Ok(Self {
            ocv_mv,
            load_ma,
            resistance_mohm,
        })
    }
}
impl Battery {
    /// Estimate available total sink current in mA. The caller also applies
    /// its thermal and supply budgets. linux: wled_get_max_avail_current.
    pub fn budget(self, leds: u8, strings: u8, ma: u8) -> u16 {
        if strings == 0 || strings > 4 || leds == 0 {
            return 0;
        }
        let strings = i64::from(strings);
        let ocv = i64::from(self.ocv_mv);
        let r = i64::from(self.resistance_mohm);
        let load = i64::from(self.load_ma);
        let safe = ocv - 400 - load * r / 1000;
        if safe <= 0 {
            return 0;
        }
        let pin = (i64::from(leds) * 3100 + 400) * 60 * strings * 1000 / 700;
        let v = ocv - (load + pin / safe) * r / 1000;
        let full = strings * i64::from(ma.min(60));
        let max = match (strings, leds) {
            _ if v <= 0 => 0,
            (3, 8) if v < 3410 => (25_396 * v / 1000 - 26_154) / 1000 * strings,
            (3, 6) if v < 2800 => (41_311 * v / 1000 - 52_334) / 1000 * strings,
            (4, 6) if v < 3400 => (26_240 * v / 1000 - 24_834) / 1000 * strings,
            _ if !matches!((strings, leds), (2, _) | (3, 6 | 8) | (4, 6)) && v < 3200 => full / 2,
            _ => full,
        };
        u16::try_from(max.clamp(0, full)).unwrap_or_default()
    }
}
