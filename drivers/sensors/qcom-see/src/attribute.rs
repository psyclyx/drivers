//! Sensor metadata. Nested tuples are traversed on demand. The caller
//! bounds tuple depth, the number of entries and acceptable field sizes.
use crate::Binary32;
use protobuf::{Message, Result, Value as Field};

/// Attribute numbers from sns_std_sensor_attr_id.
pub mod id {
    /// User-facing name.
    pub const NAME: i32 = 0;
    /// Vendor name.
    pub const VENDOR: i32 = 1;
    /// Sensor data type.
    pub const TYPE: i32 = 2;
    /// Availability.
    pub const AVAILABLE: i32 = 3;
    /// Sensor implementation version.
    pub const VERSION: i32 = 4;
    /// Interface schema names.
    pub const API: i32 = 5;
    /// Sampling rates in hertz.
    pub const RATES: i32 = 6;
    /// Supported resolutions.
    pub const RESOLUTIONS: i32 = 7;
    /// Event capacity.
    pub const FIFO_SIZE: i32 = 8;
    /// Active current.
    pub const ACTIVE_CURRENT: i32 = 9;
    /// Sleep current.
    pub const SLEEP_CURRENT: i32 = 10;
    /// Measurement ranges.
    pub const RANGES: i32 = 11;
    /// Operating modes.
    pub const OP_MODES: i32 = 12;
    /// Interrupt-driven operation.
    pub const DRI: i32 = 13;
    /// Synchronization capability.
    pub const STREAM_SYNC: i32 = 14;
    /// Event size.
    pub const EVENT_SIZE: i32 = 15;
    /// Streaming, on-change or one-shot.
    pub const STREAM_TYPE: i32 = 16;
    /// Dynamic sensor.
    pub const DYNAMIC: i32 = 17;
    /// Hardware identifier.
    pub const HW_ID: i32 = 18;
    /// Rigid body.
    pub const RIGID_BODY: i32 = 19;
    /// Physical sensor.
    pub const PHYSICAL_SENSOR: i32 = 21;
    /// Supported self-tests.
    pub const PHYSICAL_SENSOR_TESTS: i32 = 22;
    /// Current resolution.
    pub const SELECTED_RESOLUTION: i32 = 23;
    /// Current range.
    pub const SELECTED_RANGE: i32 = 24;
    /// Additional low-latency rates.
    pub const LOW_LATENCY_RATES: i32 = 25;
    /// Passive capability.
    pub const PASSIVE_REQUEST: i32 = 26;
    /// Transport MTU.
    pub const TRANSPORT_MTU_SIZE: i32 = 29;
    /// Host compatibility flag.
    pub const HLOS_INCOMPATIBLE: i32 = 30;
    /// Serial number.
    pub const SERIAL_NUM: i32 = 31;
    /// Technologies used.
    pub const TECH_USED: i32 = 32;
}

/// One sns_std_attr_event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attributes<'a>(pub(crate) Message<'a>);
impl<'a> Attributes<'a> {
    /// Walk every attribute, preserving order, including vendor-specific IDs.
    pub fn entries(self) -> impl Iterator<Item = Result<Attribute<'a>>> + 'a {
        self.0.values(1).map(|v| {
            let m = v.message()?;
            Ok(Attribute {
                id: m.required(1)?.int32()?,
                values: Values(m.required(2)?.message()?),
            })
        })
    }
    /// Look up the first occurrence of an attribute.
    pub fn find(self, id: i32) -> Result<Option<Values<'a>>> {
        for a in self.entries() {
            let a = a?;
            if a.id == id {
                return Ok(Some(a.values));
            }
        }
        Ok(None)
    }
    /// Read a string attribute with one value, accepting a C terminator.
    pub fn text(self, id: i32) -> Result<Option<&'a str>> {
        let Some(values) = self.find(id)? else {
            return Ok(None);
        };
        match values.scalar()? {
            Value::Text(s) => Ok(Some(s.strip_suffix('\0').unwrap_or(s))),
            _ => Err(protobuf::Error::Type),
        }
    }
}
/// Identified value list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attribute<'a> {
    /// Protocol or vendor identifier.
    pub id: i32,
    /// Contents.
    pub values: Values<'a>,
}

/// sns_std_attr_value, also used for nested numeric tuples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Values<'a>(Message<'a>);
impl<'a> Values<'a> {
    /// Entries can have different types within the same list.
    pub fn entries(self) -> impl Iterator<Item = Result<Value<'a>>> + 'a {
        self.0.values(1).map(|v| Value::parse(v.message()?))
    }
    /// Exactly one element.
    pub fn scalar(self) -> Result<Value<'a>> {
        let v = self.0.unique(1)?.ok_or(protobuf::Error::Missing(1))?;
        Value::parse(v.message()?)
    }
}
/// One attribute element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value<'a> {
    /// Nested values.
    Tuple(Values<'a>),
    /// UTF-8 string.
    Text(&'a str),
    /// Binary32 value.
    Float(Binary32),
    /// Signed 64-bit integer.
    Int(i64),
    /// Boolean.
    Bool(bool),
}

impl<'a> Value<'a> {
    fn parse(m: Message<'a>) -> Result<Self> {
        // The final known field of a protobuf oneof takes precedence.
        let f = m
            .fields()
            .filter(|f| (1..=5).contains(&f.number))
            .last()
            .ok_or(protobuf::Error::Missing(1))?;
        let v: Field<'a> = f.value;
        Ok(match f.number {
            1 => Self::Tuple(Values(v.message()?)),
            2 => Self::Text(v.text()?),
            3 => Self::Float(Binary32::from_bits(v.fixed32()?)),
            4 => Self::Int(v.fixed64()?.cast_signed()),
            _ => Self::Bool(v.boolean()?),
        })
    }
}
