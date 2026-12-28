//! Registers, setpoint codes and status.
use crate::{Error, Invalid, Result};

/// Identity.
pub const ID: u8 = 0x00;
/// Switching mode.
pub const CONFIG_1: u8 = 0x01;
/// Output voltage code.
pub const VOUT: u8 = 0x02;
/// Current limit code.
pub const ILIM: u8 = 0x03;
/// Status.
pub const STATUS: u8 = 0x05;
/// Boost control, writable in test mode.
pub const BOOST_CONTROL: u8 = 0x22;
/// Test mode key.
pub const TEST_MODE: u8 = 0xa7;
/// Key that opens test mode.
pub const OPEN: u8 = 0xf9;
/// Key that closes test mode. The register then reads zero.
pub const CLOSE: u8 = 0x9f;
/// Boost control bit that must be clear. Set, it turns the output switch
/// off too late in boost and lets high current flow back.
pub const BACKFLOW: u8 = 0x40;

/// Fitted chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// HL7603.
    Hl7603,
    /// HL7603A.
    Hl7603A,
}
impl Variant {
    /// Decode [`ID`].
    pub const fn decode(id: u8) -> Option<Self> {
        match id {
            0xb3 => Some(Self::Hl7603),
            0xb4 => Some(Self::Hl7603A),
            _ => None,
        }
    }
}
/// Boost target voltage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Output(u8);
impl Output {
    /// Exact voltage. The vendor driver rounds and clamps instead.
    pub const fn exact(millivolts: u16) -> Result<Self> {
        if millivolts < 2850 || millivolts > 4400 || !(millivolts - 2850).is_multiple_of(50) {
            return Err(Error::Invalid(Invalid::Output(millivolts)));
        }
        Ok(Self(((millivolts - 2850) / 50).to_le_bytes()[0]))
    }
    /// Decode [`VOUT`].
    pub const fn decode(v: u8) -> Self {
        Self(v & 0x1f)
    }
    /// Register code.
    pub const fn code(self) -> u8 {
        self.0
    }
    /// Voltage in mV.
    pub const fn millivolts(self) -> u16 {
        2850 + self.0 as u16 * 50
    }
}
/// Input current limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct CurrentLimit(u8);
impl CurrentLimit {
    /// Exact limit.
    pub const fn exact(milliamps: u16) -> Result<Self> {
        if milliamps < 4000 || milliamps > 8500 || !milliamps.is_multiple_of(500) {
            return Err(Error::Invalid(Invalid::Current(milliamps)));
        }
        Ok(Self(((milliamps - 4000) / 500).to_le_bytes()[0]))
    }
    /// Register code.
    pub const fn code(self) -> u8 {
        self.0
    }
    /// Limit in mA.
    pub const fn milliamps(self) -> u16 {
        4000 + self.0 as u16 * 500
    }
}
/// Switching mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Switching {
    /// Fixed frequency at every load.
    ForcedPwm,
    /// Pulse skipping at light load.
    AutoPfm,
}
impl Switching {
    /// New value of [`CONFIG_1`]. The vendor driver sets one bit for fixed
    /// frequency and replaces the register for pulse skipping.
    pub const fn encode(self, old: u8) -> u8 {
        match self {
            Self::ForcedPwm => old | 1,
            Self::AutoPfm => 0x68,
        }
    }
}
/// Active power path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Boosting.
    Boost,
    /// Passing the battery through.
    Bypass,
    /// The converter reports a fault, with the raw status.
    Fault(u8),
}
impl Path {
    /// Decode [`STATUS`]. Anything but the two healthy patterns is a fault.
    pub const fn decode(v: u8) -> Self {
        match v & 0x12 {
            0x10 if v != 0xff => Self::Boost,
            0 => Self::Bypass,
            _ => Self::Fault(v),
        }
    }
}
