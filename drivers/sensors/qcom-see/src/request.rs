//! sns_client_request_msg, sns_std_request and sensor payloads.
use crate::{
    Binary32, Result, Suid,
    error::{REQUEST, encode},
};
use protobuf::Writer;

/// Attribute request.
pub const ATTR: u32 = 1;
/// Flush buffered events.
pub const FLUSH: u32 = 2;
/// Debug request.
pub const DEBUG: u32 = 3;
/// Disable delivery.
pub const DISABLE: u32 = 10;
/// SUID lookup request.
pub const LOOKUP: u32 = 512;
/// Streaming configuration.
pub const STREAM: u32 = 513;
/// On-change configuration.
pub const ON_CHANGE: u32 = 514;
/// Physical self-test configuration.
pub const TEST: u32 = 515;
/// Standard event-gated sampling configuration.
pub const GATED: u32 = 518;

/// Strictly positive finite streaming rate in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate(Binary32);
impl Rate {
    /// Validate a raw sample rate.
    pub const fn new(value: Binary32) -> Option<Self> {
        if value.sign_bit() || !value.is_finite() || value.is_zero() {
            None
        } else {
            Some(Self(value))
        }
    }
    /// Convert a nonzero rate in millihertz.
    pub fn millihertz(value: u32) -> Option<Self> {
        Self::new(Binary32::from_scaled(i64::from(value), 1000)?)
    }
    /// Preserve the binary32 rate exactly.
    pub const fn hertz(self) -> Binary32 {
        self.0
    }
}

/// Processor used for suspend decisions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Processor {
    /// Sensor core.
    Ssc = 0,
    /// Application processor.
    Apps = 1,
    /// Audio DSP.
    Adsp = 2,
    /// Modem DSP.
    Mdsp = 3,
    /// Compute DSP.
    Cdsp = 4,
}

/// Delivery during suspend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Delivery {
    /// Wake the target.
    Wake = 0,
    /// Defer until the target wakes.
    Defer = 1,
}

/// Physical sensor test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Test {
    /// Software.
    Software = 0,
    /// Hardware.
    Hardware = 1,
    /// Factory calibration.
    Factory = 2,
    /// Communication.
    Communication = 3,
}

/// Client technology.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Technology {
    /// Unspecified.
    Unspecified = 0,
    /// Sensors.
    Sensors = 1,
    /// Audio.
    Audio = 2,
    /// Camera.
    Camera = 3,
    /// Location.
    Location = 4,
    /// Modem.
    Modem = 5,
    /// Bluetooth.
    Bluetooth = 6,
    /// Wi-Fi.
    Wifi = 7,
    /// Other connectivity.
    Connectivity = 8,
}

/// Resampler rate policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RateType {
    /// Fixed output rate.
    Fixed = 0,
    /// Minimum output rate.
    Minimum = 1,
}

/// Threshold criterion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ThresholdType {
    /// Relative value.
    Relative = 0,
    /// Relative percent.
    Percent = 1,
    /// Absolute value.
    Absolute = 2,
    /// Angle.
    Angle = 3,
}

/// Client batching request in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batching {
    /// Target batch duration.
    pub period: u32,
    /// Minimum retention window.
    pub flush: Option<u32>,
    /// Prefer delivery on explicit flush.
    pub flush_only: bool,
    /// Batch up to capacity.
    pub maximum: bool,
}

/// Inline resampler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resample {
    /// Rate semantics.
    pub rate: RateType,
    /// Enable filtering.
    pub filter: bool,
}

/// Inline threshold request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Threshold<'a> {
    /// Criterion.
    pub kind: ThresholdType,
    /// Thresholds in sensor units.
    pub values: &'a [Binary32],
}

/// Delivery and filtering options.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy<'a> {
    /// Suspend target.
    pub processor: Processor,
    /// Wake policy.
    pub delivery: Delivery,
    /// Event identifiers that never wake the client.
    pub defer: &'a [u32],
    /// Retention and delivery periods.
    pub batching: Option<Batching>,
    /// Do not initiate sensor activation.
    pub passive: bool,
    /// Technologies allowed for this stream.
    pub permissions: &'a [Technology],
    /// Inline rate conversion.
    pub resample: Option<Resample>,
    /// Threshold filtering.
    pub threshold: Option<Threshold<'a>>,
    /// Client technology.
    pub technology: Option<Technology>,
}

impl Policy<'_> {
    /// Application processor with immediate, wake-capable delivery.
    pub const APPS: Self = Self {
        processor: Processor::Apps,
        delivery: Delivery::Wake,
        defer: &[],
        batching: None,
        passive: false,
        permissions: &[],
        resample: None,
        threshold: None,
        technology: None,
    };
    fn validate(self) -> Result<()> {
        if self
            .batching
            .is_some_and(|b| b.flush.is_some_and(|v| v < b.period))
            || self
                .threshold
                .is_some_and(|t| t.values.is_empty() || t.values.iter().any(|v| !v.is_finite()))
        {
            return Err(REQUEST);
        }
        Ok(())
    }
    fn suspend(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        w.uint(1, self.processor as u64)?;
        w.uint(2, self.delivery as u64)?;
        for id in self.defer {
            w.fixed32(3, *id)?;
        }
        Ok(())
    }
    fn filters(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        if let Some(r) = self.resample {
            w.message(5, |w| {
                w.uint(1, r.rate as u64)?;
                w.boolean(2, r.filter)
            })?;
        }
        if let Some(t) = self.threshold {
            w.message(6, |w| {
                w.uint(1, t.kind as u64)?;
                for v in t.values {
                    w.fixed32(2, v.to_bits())?;
                }
                Ok(())
            })?;
        }
        if let Some(tech) = self.technology {
            w.uint(7, tech as u64)?;
        }
        Ok(())
    }
}
impl Batching {
    fn write(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        w.uint(1, u64::from(self.period))?;
        if let Some(t) = self.flush {
            w.uint(2, u64::from(t))?;
        }
        if self.flush_only {
            w.boolean(3, true)?;
        }
        if self.maximum {
            w.boolean(4, true)?;
        }
        Ok(())
    }
}
/// Local effect after a successful sensor response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    /// Single query without stream changes.
    Query,
    /// Enable or replace a subscription.
    Subscribe,
    /// Await the separate flush event.
    Flush,
    /// Remove a subscription.
    Disable,
}

/// Query the SUID directory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lookup<'a> {
    /// Attribute type to match, or empty to enumerate.
    pub data_type: &'a str,
    /// Subscribe to later changes.
    pub updates: bool,
    /// Return only the default sensor.
    pub default_only: bool,
}

/// Application-defined sensor protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Custom<'a> {
    /// Service message identifier.
    pub id: u32,
    /// Nested bytes, possibly empty.
    pub payload: &'a [u8],
    /// Subscription semantics.
    pub effect: Effect,
}

/// Sensor operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Query a data type.
    Lookup(Lookup<'a>),
    /// Retrieve attributes once.
    Attributes,
    /// Request diagnostic data.
    Debug,
    /// Cancel a streaming or on-change configuration.
    Disable,
    /// Flush buffered data.
    Flush,
    /// Configure continuous samples.
    Stream(Rate),
    /// Request a stream which can pause while the event gate is closed.
    Gated(Rate),
    /// Human presence detector, optionally with a threshold in metres.
    HumanPresence(Option<Binary32>),
    /// Hinge angle for the primary and secondary rigid body IDs.
    Hinge([i32; 2]),
    /// Configure on-change reporting.
    OnChange,
    /// Start a physical self-test.
    Test(Test),
    /// Reset calibration on a calibration sensor.
    ResetCalibration,
    /// Sensor-specific payload.
    Custom(Custom<'a>),
}

impl Command<'_> {
    /// Message number in the selected sensor's namespace.
    pub const fn id(self) -> u32 {
        match self {
            Self::Attributes => ATTR,
            Self::Debug => DEBUG,
            Self::Flush => FLUSH,
            Self::Disable => DISABLE,
            Self::Lookup(_) | Self::ResetCalibration | Self::HumanPresence(_) | Self::Hinge(_) => {
                LOOKUP
            }
            Self::Gated(_) => GATED,
            Self::Stream(_) => STREAM,
            Self::OnChange => ON_CHANGE,
            Self::Test(_) => TEST,
            Self::Custom(c) => c.id,
        }
    }
    /// State change to apply on acceptance.
    pub const fn effect(self) -> Effect {
        match self {
            Self::Attributes | Self::Debug | Self::Test(_) | Self::ResetCalibration => {
                Effect::Query
            }
            Self::Lookup(l) if !l.updates => Effect::Query,
            Self::Lookup(_)
            | Self::Stream(_)
            | Self::OnChange
            | Self::Gated(_)
            | Self::HumanPresence(_)
            | Self::Hinge(_) => Effect::Subscribe,
            Self::Disable => Effect::Disable,
            Self::Flush => Effect::Flush,
            Self::Custom(c) => c.effect,
        }
    }
    fn payload(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        match self {
            Self::Lookup(l) => w.message(2, |w| {
                w.text(1, l.data_type)?;
                w.boolean(2, l.updates)?;
                w.boolean(3, l.default_only)
            }),
            Self::Stream(r) | Self::Gated(r) => w.message(2, |w| w.fixed32(1, r.hertz().to_bits())),
            Self::HumanPresence(distance) => w.message(2, |w| {
                if let Some(metres) = distance {
                    w.fixed32(1, metres.to_bits())?;
                }
                Ok(())
            }),
            Self::Hinge(ids) => w.message(2, |w| {
                w.int(1, i64::from(ids[0]))?;
                w.int(1, i64::from(ids[1]))
            }),
            Self::Test(t) => w.message(2, |w| w.uint(1, t as u64)),
            Self::Custom(c) => w.bytes(2, c.payload),
            Self::Attributes
            | Self::Debug
            | Self::Flush
            | Self::OnChange
            | Self::Disable
            | Self::ResetCalibration => w.bytes(2, &[]),
        }
    }
}
/// One complete client request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Target sensor.
    pub suid: Suid,
    /// Sensor protocol.
    pub command: Command<'a>,
    /// Delivery options.
    pub policy: Policy<'a>,
}

impl<'a> Request<'a> {
    /// Use default application delivery. Customize [`Self::policy`] as needed.
    pub const fn new(suid: Suid, command: Command<'a>) -> Self {
        Self {
            suid,
            command,
            policy: Policy::APPS,
        }
    }
    /// Request the default sensor of a data type once.
    pub const fn lookup(data_type: &'a str) -> Self {
        Self::new(
            Suid::DIRECTORY,
            Command::Lookup(Lookup {
                data_type,
                updates: false,
                default_only: true,
            }),
        )
    }
    /// Check target and delivery invariants before writing.
    pub fn validate(self) -> Result<()> {
        let valid = match self.command {
            Command::Lookup(l) => {
                self.suid == Suid::DIRECTORY && !l.data_type.as_bytes().contains(&0)
            }
            Command::Custom(c) => {
                matches!(c.id,1..=127|512..=767) && !matches!(c.id, FLUSH | DISABLE)
            }
            Command::HumanPresence(Some(d)) => {
                self.suid != Suid::DIRECTORY && !d.sign_bit() && d.is_finite()
            }
            Command::Stream(_)
            | Command::Gated(_)
            | Command::HumanPresence(None)
            | Command::Hinge(_)
            | Command::OnChange
            | Command::Test(_)
            | Command::ResetCalibration => self.suid != Suid::DIRECTORY,
            _ => true,
        };
        if !valid {
            return Err(REQUEST);
        }
        self.policy.validate()
    }
    pub(crate) fn standard(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        let p = self.policy;
        if let Some(b) = p.batching {
            w.message(1, |w| b.write(w))?;
        }
        self.command.payload(w)?;
        if p.passive {
            w.boolean(3, true)?;
        }
        if !p.permissions.is_empty() {
            w.message(4, |w| {
                for t in p.permissions {
                    w.uint(1, *t as u64)?;
                }
                Ok(())
            })?;
        }
        Ok(())
    }
    pub(crate) fn write(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        self.suid.encode(w, 1)?;
        w.fixed32(2, self.command.id())?;
        w.message(3, |w| self.policy.suspend(w))?;
        w.message(4, |w| self.standard(w))?;
        self.policy.filters(w)
    }
    /// Encode sns_client_request_msg without a transport envelope.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let mut w = Writer::new(dst);
        self.write(&mut w).map_err(encode)?;
        Ok(w.len())
    }
}
