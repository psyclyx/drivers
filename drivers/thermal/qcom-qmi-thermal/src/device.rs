//! Device inventory, trip evaluation and retained settings.
use crate::{
    Action, Cause, Error, Invalid, Result,
    error::{DEVICE, LEVEL, LIMITS, TEMPERATURE},
};
use binary32::Binary32;
use qmi::thermal::{NAME, sensor};
/// Bounded device identifier in its advertised case.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name {
    len: u8,
    value: [u8; NAME],
}
impl Name {
    const EMPTY: Self = Self {
        len: 0,
        value: [0; NAME],
    };
    /// Validate and retain a device identifier.
    pub fn new(raw: &[u8]) -> Result<Self> {
        if raw.is_empty() || raw.len() > NAME || raw.contains(&0) {
            return Err(Error::Invalid(Invalid::Name));
        }
        let mut out = Self::EMPTY;
        out.value[..raw.len()].copy_from_slice(raw);
        out.len = raw.len() as u8;
        Ok(out)
    }
    /// Advertised bytes without any length prefix.
    pub fn bytes(&self) -> &[u8] {
        &self.value[..usize::from(self.len)]
    }
    /// Linux compares thermal identifiers ignoring ASCII case.
    pub fn matches(&self, raw: &[u8]) -> bool {
        self.bytes().eq_ignore_ascii_case(raw)
    }
}
/// Convert raw binary32 Celsius to rounded millidegrees.
pub(crate) fn decode(raw: u32) -> Result<i32> {
    Binary32::from_bits(raw)
        .scaled(1000)
        .and_then(|x| i32::try_from(x).ok())
        .ok_or(TEMPERATURE)
}
fn encode(value: i32) -> Result<u32> {
    let bits = Binary32::from_scaled(i64::from(value), 1000)
        .ok_or(LIMITS)?
        .to_bits();
    if decode(bits) != Ok(value) {
        return Err(LIMITS);
    }
    Ok(bits)
}
/// Trip boundary reached.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trip {
    /// Upper threshold.
    High,
    /// Lower threshold.
    Low,
}

/// Optional thresholds in millidegrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Limits {
    /// Inclusive low threshold.
    pub low: Option<i32>,
    /// Inclusive high threshold.
    pub high: Option<i32>,
}

impl Limits {
    /// Disable both trips.
    pub const OFF: Self = Self {
        low: None,
        high: None,
    };
    /// Evaluate a reading against the active limits.
    pub fn trip(self, value: i32) -> Option<Trip> {
        if self.high.is_some_and(|h| value >= h) {
            Some(Trip::High)
        } else if self.low.is_some_and(|l| value <= l) {
            Some(Trip::Low)
        } else {
            None
        }
    }
    /// Version two of the service has millidegrees, version one binary32.
    pub(crate) fn registration(self, name: &[u8], v2: bool) -> Result<sensor::Registration<'_>> {
        let encode = |v: i32| if v2 { Ok(v.cast_unsigned()) } else { encode(v) };
        if matches!((self.low,self.high),(Some(l),Some(h)) if l>=h) {
            return Err(LIMITS);
        }
        Ok(sensor::Registration {
            name,
            current: false,
            high: self.high.map(encode).transpose()?,
            low: self.low.map(encode).transpose()?,
            sequence: None,
        })
    }
}
/// One temperature sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Signed temperature in millidegrees Celsius.
    pub milli_celsius: i32,
    /// Firmware trigger.
    pub cause: Cause,
    /// Sequence echo, when present.
    pub sequence: Option<u32>,
}

/// Cooling state for one device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Levels {
    /// Advertised maximum vote.
    pub maximum: u8,
    /// Last accepted vote or queried request.
    pub requested: Option<u8>,
    /// Effective level from notifications or a query.
    pub current: Option<u8>,
    /// Level updates enabled.
    pub subscribed: bool,
    /// Most recent local vote.
    pub vote: Option<u8>,
}

impl Levels {
    pub(crate) const fn check(self, value: u8) -> Result<u8> {
        if value > self.maximum {
            Err(LEVEL)
        } else {
            Ok(value)
        }
    }
}
/// Sensor state for one device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thermal {
    /// Programmed trips.
    pub limits: Limits,
    /// Most recent sample.
    pub reading: Option<Reading>,
}

/// Device state in the current inventory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device {
    /// Remote name.
    pub name: Name,
    /// Live temperature state for a sensor.
    pub thermal: Option<Thermal>,
    /// Live control state for a mitigation device.
    pub cooling: Option<Levels>,
}
impl Device {
    /// An unused storage entry.
    pub const EMPTY: Self = Self {
        name: Name::EMPTY,
        thermal: None,
        cooling: None,
    };
    pub(crate) const fn new(name: Name, maximum: Option<u8>) -> Self {
        match maximum {
            None => Self {
                name,
                thermal: Some(Thermal {
                    limits: Limits::OFF,
                    reading: None,
                }),
                cooling: None,
            },
            Some(maximum) => Self {
                name,
                thermal: None,
                cooling: Some(Levels {
                    maximum,
                    requested: None,
                    current: None,
                    subscribed: false,
                    vote: None,
                }),
            },
        }
    }
    /// Snapshot the last acknowledged local settings. Never copies
    /// another client's effective level into a new local vote.
    pub fn profile(self) -> Option<Profile> {
        if let Some(t) = self.thermal {
            return Some(Profile::Sensor(self.name, t.limits));
        }
        self.cooling
            .map(|v| Profile::Cooling(self.name, v.vote, v.subscribed))
    }
    pub(crate) fn release(self, index: usize) -> Option<Command> {
        if self.thermal.is_some_and(|t| t.limits != Limits::OFF) {
            return Some(Command::Trip(index, Limits::OFF));
        }
        let c = self.cooling?;
        if c.subscribed {
            return Some(Command::Cool(index, Action::Subscribe(false)));
        }
        c.vote
            .is_some_and(|v| v != 0)
            .then_some(Command::Cool(index, Action::Set(0)))
    }
}
/// One command on a connected service. Indices follow the inventory
/// for this connection and expire on disconnect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Enumerate devices before normal requests.
    List,
    /// Request the next current temperature.
    Read(usize),
    /// Set or clear a sensor's thresholds.
    Trip(usize, Limits),
    /// Control a mitigation device.
    Cool(usize, Action),
}
/// Settings saved for a later connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    /// Thresholds.
    Sensor(Name, Limits),
    /// Local vote and subscription.
    Cooling(Name, Option<u8>, bool),
}
impl Profile {
    /// Resolve against a fresh inventory and validate all settings
    /// before issuing the first command. Apply to a reset endpoint.
    pub fn resolve(self, devices: &[Device]) -> Result<[Option<Command>; 2]> {
        let name = match self {
            Self::Sensor(n, _) | Self::Cooling(n, _, _) => n,
        };
        let i = devices
            .iter()
            .position(|d| d.name.matches(name.bytes()))
            .ok_or(DEVICE)?;
        match self {
            Self::Sensor(_, t) => {
                devices[i].thermal.ok_or(DEVICE)?;
                t.registration(name.bytes(), false)?;
                Ok([Some(Command::Trip(i, t)), None])
            }
            Self::Cooling(_, vote, on) => {
                let c = devices[i].cooling.ok_or(DEVICE)?;
                if vote.is_some_and(|v| v > c.maximum) {
                    return Err(Error::Invalid(Invalid::Level));
                }
                Ok([
                    vote.map(|v| Command::Cool(i, Action::Set(v))),
                    on.then_some(Command::Cool(i, Action::Subscribe(true))),
                ])
            }
        }
    }
}
/// One notification for a known device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Notice {
    /// Sensor index, sample and the crossed local boundary, if any.
    Temperature(usize, Reading, Option<Trip>),
    /// Cooling index and applied mitigation level.
    Cooling(usize, u8),
}
