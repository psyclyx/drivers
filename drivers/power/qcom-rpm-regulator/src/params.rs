//! linux: rpm-smd-regulator.c params, rpm_vreg_aggregate_params and
//! rpm_vreg_set_mode. The unused bypa key has no supported regulator type.
use crate::{Error, Invalid, Result};
use regulator::{LinearRange, map_ranges};
/// PMIC generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Generation {
    /// PMIC4 mode encodings.
    Pmic4,
    /// PMIC5 mode encodings.
    Pmic5,
}

/// Regulator hardware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Type {
    /// Low-dropout linear regulator.
    Ldo(Generation),
    /// Switching regulator or voltage railway.
    Smps,
    /// Voltage switch.
    Switch,
    /// Negative charge pump.
    Ncp,
    /// Buck-boost.
    Bob(Generation),
}

/// Load-dependent operating mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Pass through.
    Standby,
    /// Force low-power mode.
    Idle,
    /// Automatic or high-power LDO mode.
    Normal,
    /// Force PWM.
    Fast,
}

/// Buck-boost operating point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Threshold {
    /// Minimum load in microamps.
    pub min_ua: u32,
    /// Mode at and above the threshold.
    pub mode: Mode,
}

/// Power states covered by a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// Active state only.
    Active,
    /// Sleep state only.
    Sleep,
    /// Active and sleep.
    Both,
}

/// RPM regulator parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Key {
    /// Software enable.
    Enable,
    /// Output voltage in microvolts.
    Voltage,
    /// Load in milliamps.
    Current,
    /// LDO mode.
    LdoMode,
    /// Switching regulator mode.
    SmpsMode,
    /// Pin enable mask.
    PinEnable,
    /// Pin mode mask.
    PinMode,
    /// Switching frequency selector.
    Frequency,
    /// Charge pump headroom in microvolts.
    Headroom,
    /// Quiet mode.
    Quiet,
    /// Frequency change reason.
    Reason,
    /// Voltage corner in firmware units.
    Corner,
    /// Minimum corner.
    FloorCorner,
    /// Voltage level.
    Level,
    /// Minimum voltage level.
    FloorLevel,
    /// Buck-boost mode.
    BobMode,
    /// First pin voltage in microvolts.
    PinVoltage1,
    /// Second pin voltage in microvolts.
    PinVoltage2,
    /// Third pin voltage in microvolts.
    PinVoltage3,
}

impl Key {
    /// Complete firmware parameter set in transmission order.
    pub const ALL: [Self; 19] = [
        Self::Enable,
        Self::Voltage,
        Self::Current,
        Self::LdoMode,
        Self::SmpsMode,
        Self::PinEnable,
        Self::PinMode,
        Self::Frequency,
        Self::Headroom,
        Self::Quiet,
        Self::Reason,
        Self::Corner,
        Self::FloorCorner,
        Self::Level,
        Self::FloorLevel,
        Self::BobMode,
        Self::PinVoltage1,
        Self::PinVoltage2,
        Self::PinVoltage3,
    ];
    /// Little-endian firmware key.
    pub const fn code(self) -> u32 {
        u32::from_le_bytes(*match self {
            Self::Enable => b"swen",
            Self::Voltage => b"uv\0\0",
            Self::Current => b"ma\0\0",
            Self::LdoMode => b"lsmd",
            Self::SmpsMode => b"ssmd",
            Self::PinEnable => b"pcen",
            Self::PinMode => b"pcmd",
            Self::Frequency => b"freq",
            Self::Headroom => b"hr\0\0",
            Self::Quiet => b"qm\0\0",
            Self::Reason => b"resn",
            Self::Corner => b"corn",
            Self::FloorCorner => b"vfc\0",
            Self::Level => b"vlvl",
            Self::FloorLevel => b"vfl\0",
            Self::BobMode => b"bobm",
            Self::PinVoltage1 => b"pcv1",
            Self::PinVoltage2 => b"pcv2",
            Self::PinVoltage3 => b"pcv3",
        })
    }
    /// Check supported regulators and code range before transmission.
    /// The firmware also accepts raw initial LDO and buck-boost mode
    /// fields. Use [`Parameters::mode`] to encode running modes.
    pub const fn accepts(self, ty: Type, value: u32) -> bool {
        use Generation::{Pmic4, Pmic5};
        match self {
            // linux: rpm_vreg_device_probe copies init values verbatim.
            // Runtime mode selection uses the generation's hardware codes.
            Self::LdoMode => match ty {
                Type::Ldo(Pmic4) => value <= 1,
                Type::Ldo(Pmic5) => matches!(value, 0 | 1 | 4 | 7),
                _ => false,
            },
            Self::BobMode => match ty {
                Type::Bob(Pmic4) => value <= 3,
                Type::Bob(Pmic5) => matches!(value, 0..=4 | 6 | 7),
                _ => false,
            },
            Self::Enable => value <= 1,
            Self::Voltage => {
                matches!(ty, Type::Ldo(_) | Type::Smps | Type::Ncp | Type::Bob(_))
                    && value <= 0x07ff_ffff
            }
            Self::Current => matches!(ty, Type::Smps) && value <= 0x1fff,
            Self::Quiet | Self::SmpsMode => matches!(ty, Type::Smps) && value <= 2,
            Self::PinEnable => {
                matches!(ty, Type::Ldo(_) | Type::Smps | Type::Switch) && value <= 15
            }
            Self::PinMode => matches!(ty, Type::Smps | Type::Switch) && value <= 31,
            Self::Frequency => matches!(ty, Type::Smps | Type::Ncp) && value <= 31,
            Self::Headroom => matches!(ty, Type::Ncp) && value <= 0x7fff_ffff,
            Self::Reason => matches!(ty, Type::Smps | Type::Ncp) && value <= 8,
            // linux: rpm_vreg_device_set_voltage_index allows LDOs to
            // vote railway keys too, even when only switchers take the
            // corresponding initial property.
            Self::FloorCorner | Self::Corner => {
                matches!(ty, Type::Smps | Type::Ldo(_)) && value <= 6
            }
            Self::FloorLevel | Self::Level => {
                matches!(ty, Type::Smps | Type::Ldo(_)) && value <= 0xffff
            }
            Self::PinVoltage2 | Self::PinVoltage3 | Self::PinVoltage1 => {
                matches!(ty, Type::Bob(_)) && value <= 0x07ff_ffff
            }
        }
    }
    pub(crate) const fn sleep_zero(self, ty: Type) -> bool {
        // A PMIC5 mode of zero is only supplied as an initial setting.
        // Leave the active mode inherited unless a sleeper votes a mode.
        !matches!(
            (self, ty),
            (Self::LdoMode, Type::Ldo(Generation::Pmic5))
                | (Self::BobMode, Type::Bob(Generation::Pmic5))
        ) && self.accepts(ty, 0)
    }
    pub(crate) fn merge(self, left: u32, right: u32) -> Result<u32> {
        Ok(match self {
            Self::Current => left
                .checked_add(right)
                .filter(|&v| v <= 0x1fff)
                .ok_or(Error::Invalid(Invalid::Load))?,
            Self::PinEnable | Self::PinMode => left | right,
            Self::Frequency => left.min(right),
            _ => left.max(right),
        })
    }
}
const MISSING: u32 = u32::MAX;
/// Sparse settings. Absence and an explicit zero vote are distinct.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Parameters {
    words: [u32; Key::ALL.len()],
}
impl Default for Parameters {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl Parameters {
    /// No local demands.
    pub const EMPTY: Self = Self {
        words: [MISSING; Key::ALL.len()],
    };
    /// Read one supplied value.
    pub const fn get(&self, key: Key) -> Option<u32> {
        let x = self.words[key as usize];
        if x == MISSING { None } else { Some(x) }
    }
    /// Add or replace a raw firmware field after checking its range and type.
    pub fn with(mut self, ty: Type, key: Key, value: u32) -> Result<Self> {
        if !key.accepts(ty, value) {
            return Err(Error::Invalid(Invalid::Parameter(key)));
        }
        self.words[key as usize] = value;
        Ok(self)
    }
    /// Stop contributing a field.
    pub const fn without(mut self, key: Key) -> Self {
        self.words[key as usize] = MISSING;
        self
    }
    /// Software enable.
    pub const fn enabled(mut self, on: bool) -> Self {
        self.words[Key::Enable as usize] = on as u32;
        self
    }
    /// Select an output voltage from the supplied hardware ranges.
    pub fn voltage(
        self,
        ty: Type,
        ranges: &[LinearRange],
        min_uv: u32,
        max_uv: u32,
    ) -> Result<Self> {
        let sel = map_ranges(ranges, min_uv, max_uv).ok_or(Error::Invalid(Invalid::Voltage))?;
        self.with(ty, Key::Voltage, sel.uv)
    }
    /// Encode the physical operating mode. For SMPS this clamps the
    /// requested current to one side of the high-power threshold.
    pub fn mode(self, ty: Type, mode: Mode, hpm_ua: u32) -> Result<Self> {
        use Generation::{Pmic4, Pmic5};
        let (key, value) = match (ty, mode) {
            (Type::Ldo(Pmic4), Mode::Idle) => (Key::LdoMode, 0),
            (Type::Ldo(Pmic4), Mode::Normal) => (Key::LdoMode, 1),
            (Type::Ldo(Pmic5), Mode::Idle) => (Key::LdoMode, 4),
            (Type::Ldo(Pmic5), Mode::Normal) => (Key::LdoMode, 7),
            (Type::Smps, Mode::Idle | Mode::Normal) if hpm_ua != 0 => {
                let current = self.get(Key::Current).unwrap_or(0);
                let hpm = hpm_ua.div_ceil(1000);
                (
                    Key::Current,
                    if mode == Mode::Normal {
                        current.max(hpm)
                    } else {
                        current.min(hpm - 1)
                    },
                )
            }
            (Type::Bob(Pmic4), _) => (Key::BobMode, mode as u32),
            (Type::Bob(Pmic5), _) => (Key::BobMode, [2, 4, 6, 7][mode as usize]),
            _ => return Err(Error::Invalid(Invalid::Mode)),
        };
        self.with(ty, key, value)
    }
    /// Set total load in microamps including any standing system load.
    /// SMPS firmware consumes milliamps. Round up to keep headroom.
    pub fn load(self, ty: Type, ua: u32, hpm_ua: u32) -> Result<Self> {
        match ty {
            Type::Smps => self.with(ty, Key::Current, ua.div_ceil(1000)),
            Type::Ldo(_) if hpm_ua > 0 => self.mode(
                ty,
                if ua >= hpm_ua {
                    Mode::Normal
                } else {
                    Mode::Idle
                },
                hpm_ua,
            ),
            _ => Err(Error::Invalid(Invalid::Load)),
        }
    }
    /// Select a buck-boost mode by ascending load thresholds.
    pub fn bob_load(self, generation: Generation, ua: u32, table: &[Threshold]) -> Result<Self> {
        if table.is_empty() || table.windows(2).any(|w| w[0].min_ua >= w[1].min_ua) {
            return Err(Error::Invalid(Invalid::Load));
        }
        let i = table.partition_point(|t| t.min_ua <= ua).saturating_sub(1);
        self.mode(Type::Bob(generation), table[i].mode, 0)
    }
    /// Merge a consumer, rejecting conflicting parameters before updating
    /// the destination. A current sum must still fit in the firmware field.
    pub fn aggregate(mut self, ty: Type, other: &Self) -> Result<Self> {
        for key in Key::ALL {
            if self.get(key).is_some_and(|v| !key.accepts(ty, v)) {
                return Err(Error::Invalid(Invalid::Parameter(key)));
            }
            if let Some(v) = other.get(key) {
                if !key.accepts(ty, v) {
                    return Err(Error::Invalid(Invalid::Parameter(key)));
                }
                self.words[key as usize] = if let Some(prev) = self.get(key) {
                    key.merge(prev, v)?
                } else {
                    v
                };
            }
        }
        Ok(self)
    }
    pub(crate) fn mask(&self) -> u32 {
        let mut m = 0;
        for key in Key::ALL {
            if self.get(key).is_some() {
                m |= 1 << key as u8;
            }
        }
        m
    }
}
/// One consumer's vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Power contexts.
    pub scope: Scope,
    /// Fields to add to the aggregate.
    pub params: Parameters,
}

impl Request {
    /// Contribute to both power contexts.
    pub const fn both(params: Parameters) -> Self {
        Self {
            scope: Scope::Both,
            params,
        }
    }
}
