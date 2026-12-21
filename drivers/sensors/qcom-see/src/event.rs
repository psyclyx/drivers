//! sns_client_event_msg. The event ID space above 255 belongs to each
//! sensor. Select a schema from the sensor's advertised API attributes.
use crate::{Binary32, Suid, attribute::Attributes};
use protobuf::{Error, Message, Result, Value};

mod specialized;
pub use specialized::{
    Calibration, ContextData, DebugData, DebugReport, DeviceContext, DeviceModes, Physical,
    Proximity, Sar, TestResult,
};

/// Attribute report.
pub const ATTR: u32 = 128;
/// Flush completion.
pub const FLUSH: u32 = 129;
/// Standard error.
pub const ERROR: u32 = 130;
/// Debug response.
pub const DEBUG: u32 = 131;
/// Resampler configuration.
pub const RESAMPLER: u32 = 133;
/// Physical configuration or SUID results.
pub const CONFIG: u32 = 768;
/// SUID discovery complete.
pub const DISCOVERY: u32 = 769;
/// Calibration update.
pub const CALIBRATION: u32 = 1022;
/// Standard sensor sample.
pub const SAMPLE: u32 = 1025;
/// Physical self-test result.
pub const TEST: u32 = 1026;

/// Convert unsigned firmware timer ticks to truncated nanoseconds from
/// the same epoch. The caller supplies the frequency and host time offset.
pub fn nanoseconds(ticks: u64, hz: u64) -> Option<u64> {
    u64::try_from((u128::from(ticks) * 1_000_000_000).checked_div(u128::from(hz))?).ok()
}

/// One report for a single SUID, possibly containing different event types.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batch<'a> {
    /// Sensor that produced the report.
    pub suid: Suid,
    msg: Message<'a>,
}
impl<'a> Batch<'a> {
    /// Validate all envelope headers before exposing the batch. Payloads
    /// retain sensor-specific formats and are interpreted by [`Event::decode`].
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let msg = Message::parse(bytes)?;
        let suid = Suid::parse(msg.required(1)?.message()?)?;
        for value in msg.values(2) {
            Event::parse(suid, value)?;
        }
        Ok(Self { suid, msg })
    }
    /// Walk all events in their original order.
    pub fn events(self) -> impl Iterator<Item = Event<'a>> + 'a {
        self.msg
            .values(2)
            .map(move |value| Event::parse(self.suid, value).expect("validated event header"))
    }
}
/// Firmware event with borrowed payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event<'a> {
    /// Originating sensor.
    pub suid: Suid,
    /// Protocol event number.
    pub id: u32,
    /// Sensor ticks.
    pub timestamp: u64,
    /// Nested sensor-specific event.
    pub payload: &'a [u8],
}

impl<'a> Event<'a> {
    fn parse(suid: Suid, value: Value<'a>) -> Result<Self> {
        let m = value.message()?;
        Ok(Self {
            suid,
            id: m.required(1)?.fixed32()?,
            timestamp: m.required(2)?.fixed64()?,
            payload: m.required(3)?.bytes()?,
        })
    }
    /// Decode common event types and events of the indicated sensor API.
    /// Unrecognized IDs preserve the entire payload for extension decoders.
    pub fn decode(self, schema: Schema) -> Result<Data<'a>> {
        let p = || Message::parse(self.payload);
        let data = match self.id {
            ATTR => Data::Attributes(Attributes(p()?)),
            FLUSH => Data::Flushed,
            ERROR => Data::Error(p()?.required(1)?.uint32()?),
            DEBUG => Data::Debug(DebugReport::parse(p()?)?),
            RESAMPLER => Data::Resampled(optional_float(p()?, 1)?),
            CONFIG if self.suid == Suid::DIRECTORY => Data::Lookup(Found::parse(p()?)?),
            DISCOVERY if self.suid == Suid::DIRECTORY => Data::Discovered,
            _ if schema == Schema::Opaque => Data::Opaque(self.payload),
            CONFIG => Data::Configured(Physical::parse(p()?)?),
            TEST => Data::Tested(TestResult::parse(p()?)?),
            SAMPLE => Data::Sample(Sample::parse(p()?)?),
            _ => return self.specialized(schema),
        };
        Ok(data)
    }
}
/// Sensor API for overlapping event identifiers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Schema {
    /// Framework messages only.
    Opaque,
    /// Physical configuration, test and sample events.
    Standard,
    /// Calibration coefficients.
    Calibration,
    /// Proximity and raw ADC.
    Proximity,
    /// SAR status and vendor data.
    Sar,
    /// Hall sensor.
    Hall,
    /// Absolute motion detector.
    Motion,
    /// Device orientation.
    Orientation,
    /// Step count.
    Pedometer,
    /// Presence detector.
    Presence,
    /// Device mode list.
    DeviceMode,
    /// Sensor-specific device context state and nested data.
    DeviceContext,
    /// Standard event-gated stream.
    Gated,
    /// Significant motion.
    SignificantMotion,
    /// Persistent motion.
    PersistentMotion,
    /// Persistent stationary.
    PersistentStationary,
    /// Tilt detector.
    Tilt,
    /// Table detection.
    OnTable,
}

/// Decoded event payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Data<'a> {
    /// Sensor metadata.
    Attributes(Attributes<'a>),
    /// All pending events delivered.
    Flushed,
    /// Standard sensor error number.
    Error(u32),
    /// Debug report.
    Debug(DebugReport<'a>),
    /// Resampler rate.
    Resampled(Option<Binary32>),
    /// Data type resolution.
    Lookup(Found<'a>),
    /// Directory ready.
    Discovered,
    /// Physical sensor configuration.
    Configured(Physical<'a>),
    /// Sensor readings.
    Sample(Sample<'a>),
    /// Self-test result.
    Tested(TestResult<'a>),
    /// Calibration coefficients.
    Calibrated(Calibration<'a>),
    /// Proximity status.
    Proximity(Proximity),
    /// SAR report.
    Sar(Sar<'a>),
    /// Near state and reliability.
    Hall(bool, Accuracy),
    /// Absolute motion state.
    Motion(u32),
    /// Orientation, including unknown.
    Orientation(i32),
    /// Cumulative step count.
    Steps(u32),
    /// Presence state.
    Presence(u32),
    /// Operating mode and state pairs.
    DeviceMode(DeviceModes<'a>),
    /// Device context with an optional sensor-specific payload.
    Context(DeviceContext<'a>),
    /// Firmware converted this gated subscription to an ordinary stream.
    Ungated,
    /// Empty trigger event.
    Detected(Schema),
    /// Unrecognized event.
    Opaque(&'a [u8]),
}

/// One directory response. The SUID list can be empty.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Found<'a> {
    /// Sensor data type from sns_suid_event.
    pub data_type: &'a str,
    m: Message<'a>,
}
impl<'a> Found<'a> {
    fn parse(m: Message<'a>) -> Result<Self> {
        let s = m.required(1)?.text()?;
        Ok(Self {
            data_type: s.strip_suffix('\0').unwrap_or(s),
            m,
        })
    }
    /// All matching sensor IDs in firmware order.
    pub fn sensors(self) -> impl Iterator<Item = Result<Suid>> + 'a {
        self.m.values(2).map(|v| Suid::parse(v.message()?))
    }
}
/// Sample status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Accuracy {
    /// Sensor not yet reliable.
    Unreliable = 0,
    /// Low.
    Low = 1,
    /// Medium.
    Medium = 2,
    /// High.
    High = 3,
}

impl Accuracy {
    fn read(m: Message<'_>, slot: u32) -> Result<Self> {
        match m.required(slot)?.uint32()? {
            0 => Ok(Self::Unreliable),
            1 => Ok(Self::Low),
            2 => Ok(Self::Medium),
            3 => Ok(Self::High),
            _ => Err(Error::Type),
        }
    }
}
/// Repeated binary32 data in packed, unpacked or mixed segments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Floats<'a> {
    m: Message<'a>,
    slot: u32,
}
impl<'a> Floats<'a> {
    fn new(m: Message<'a>, slot: u32) -> Self {
        Self { m, slot }
    }
    /// Iterate the original wire bits, including special values.
    pub fn values(self) -> impl Iterator<Item = Result<Binary32>> + 'a {
        self.m
            .fixed32s(self.slot)
            .map(|n| n.map(Binary32::from_bits))
    }
    /// Read an exact-sized vector.
    pub fn read<const N: usize>(self) -> Result<[Binary32; N]> {
        let mut iter = self.values();
        let mut out = [Binary32::from_bits(0); N];
        for v in &mut out {
            *v = iter.next().ok_or(Error::Length)??;
        }
        if let Some(v) = iter.next() {
            v?;
            return Err(Error::Length);
        }
        Ok(out)
    }
    /// Convert an exact-sized vector to signed integer subunits.
    pub fn scaled<const N: usize>(self, units: u32) -> Result<[i64; N]> {
        let mut out = [0; N];
        for (v, n) in out.iter_mut().zip(self.read::<N>()?) {
            *v = n.scaled(units).ok_or(Error::Overflow)?;
        }
        Ok(out)
    }
}
fn optional_float(m: Message<'_>, slot: u32) -> Result<Option<Binary32>> {
    Ok(m.get(slot)
        .map(Value::fixed32)
        .transpose()?
        .map(Binary32::from_bits))
}
/// sns_std_sensor_event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample<'a> {
    /// Axes in advertised sensor units.
    pub data: Floats<'a>,
    /// Reliability.
    pub accuracy: Accuracy,
}

impl<'a> Sample<'a> {
    fn parse(m: Message<'a>) -> Result<Self> {
        Ok(Self {
            data: Floats::new(m, 1),
            accuracy: Accuracy::read(m, 2)?,
        })
    }
}
