//! Sensor-specific event decoders from the QSH sns_*.proto interfaces.
use super::{Accuracy, CALIBRATION, Data, Event, Floats, Schema, optional_float};
use crate::Binary32;
use protobuf::{Message, Result, Value};

/// sns_std_sensor_physical_config_event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Physical<'a> {
    /// Sampling rate.
    pub rate: Option<Binary32>,
    /// Hardware FIFO watermark.
    pub watermark: Option<u32>,
    /// Measurement range.
    pub range: Floats<'a>,
    /// Selected resolution.
    pub resolution: Option<Binary32>,
    /// Operating mode.
    pub mode: Option<&'a str>,
    /// Active current.
    pub current: Option<u32>,
    /// Synchronized stream.
    pub synchronous: Option<bool>,
    /// Interrupt-driven stream.
    pub interrupts: Option<bool>,
    /// Data acquisition engine watermark.
    pub dae_watermark: Option<u32>,
    /// Synchronization timestamp.
    pub anchor: Option<u64>,
}

impl<'a> Physical<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        Ok(Self {
            rate: optional_float(m, 1)?,
            watermark: m.get(2).map(Value::uint32).transpose()?,
            range: Floats::new(m, 3),
            resolution: optional_float(m, 4)?,
            mode: m.get(5).map(Value::text).transpose()?,
            current: m.get(6).map(Value::uint32).transpose()?,
            synchronous: m.get(7).map(Value::boolean).transpose()?,
            interrupts: m.get(8).map(Value::boolean).transpose()?,
            dae_watermark: m.get(9).map(Value::uint32).transpose()?,
            anchor: m.get(10).map(Value::uint).transpose()?,
        })
    }
}
/// Optional debug binary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DebugData<'a> {
    /// Schema name.
    pub filename: &'a str,
    /// Nested message type.
    pub id: u32,
    /// Raw bytes.
    pub payload: &'a [u8],
}

/// One debug fragment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DebugReport<'a> {
    /// Further responses expected.
    pub partial: bool,
    /// Text output.
    pub text: Option<&'a str>,
    /// Binary output.
    pub binary: Option<DebugData<'a>>,
}

impl<'a> DebugReport<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let binary = if let Some(v) = m.get(3) {
            let b = v.message()?;
            Some(DebugData {
                filename: b.required(1)?.text()?,
                id: b.required(2)?.uint32()?,
                payload: b.required(3)?.bytes()?,
            })
        } else {
            None
        };
        Ok(Self {
            partial: m.get(1).map(Value::boolean).transpose()?.unwrap_or(false),
            text: m.get(2).map(Value::text).transpose()?,
            binary,
        })
    }
}
/// Physical self-test outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TestResult<'a> {
    /// Reported success.
    pub passed: bool,
    /// Test number.
    pub kind: u32,
    /// Sensor-specific details.
    pub detail: Option<&'a [u8]>,
}

impl<'a> TestResult<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        Ok(Self {
            passed: m.required(1)?.boolean()?,
            kind: m.required(2)?.uint32()?,
            detail: m.get(3).map(Value::bytes).transpose()?,
        })
    }
}
/// Bias, scale and correction matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration<'a> {
    /// Per-axis bias.
    pub bias: Floats<'a>,
    /// Scale factors.
    pub scale: Floats<'a>,
    /// Compensation matrix.
    pub matrix: Floats<'a>,
    /// Calibration quality.
    pub accuracy: Accuracy,
    /// Optional revision.
    pub id: Option<u32>,
}

/// Proximity event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Proximity {
    /// Object detected.
    pub near: bool,
    /// Raw ADC value.
    pub adc: u32,
    /// Sensor status.
    pub accuracy: Accuracy,
}

/// SAR event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sar<'a> {
    /// Object detected.
    pub near: bool,
    /// Additional sensor data.
    pub data: Option<&'a [u8]>,
    /// Sensor status.
    pub accuracy: Accuracy,
}

/// Sensor-specific nested message in a device context event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContextData<'a> {
    /// Message number in the sensor's namespace.
    pub id: Option<u32>,
    /// Nested payload. It may be present but empty.
    pub payload: Option<&'a [u8]>,
}
/// Device context event. State values 0, 1 and 2 mean unknown,
/// not detected and detected. Additional values remain visible.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceContext<'a> {
    /// State when supplied.
    pub state: Option<u32>,
    /// Optional data, for example a table-detection message.
    pub data: Option<ContextData<'a>>,
}
impl<'a> DeviceContext<'a> {
    fn parse(m: Message<'a>) -> Result<Self> {
        let data = m
            .get(2)
            .map(|v| {
                let inner = v.message()?;
                Ok(ContextData {
                    id: inner.get(1).map(Value::fixed32).transpose()?,
                    payload: inner.get(2).map(Value::bytes).transpose()?,
                })
            })
            .transpose()?;
        Ok(Self {
            state: m.get(1).map(Value::uint32).transpose()?,
            data,
        })
    }
}
/// Device mode changes in one report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceModes<'a>(Message<'a>);
impl<'a> DeviceModes<'a> {
    /// Read each (mode, state) pair.
    pub fn entries(self) -> impl Iterator<Item = Result<(u32, u32)>> + 'a {
        self.0.values(1).map(|v| {
            let m = v.message()?;
            Ok((m.required(1)?.uint32()?, m.required(2)?.uint32()?))
        })
    }
}
impl<'a> Event<'a> {
    pub(super) fn specialized(self, schema: Schema) -> Result<Data<'a>> {
        let p = || Message::parse(self.payload);
        Ok(match (schema, self.id) {
            (Schema::Calibration, CALIBRATION) => {
                let m = p()?;
                Data::Calibrated(Calibration {
                    bias: Floats::new(m, 1),
                    scale: Floats::new(m, 2),
                    matrix: Floats::new(m, 3),
                    accuracy: Accuracy::read(m, 4)?,
                    id: m.get(5).map(Value::fixed32).transpose()?,
                })
            }
            (Schema::Proximity, 769 | 1031) => {
                let m = p()?;
                Data::Proximity(Proximity {
                    near: m.required(1)?.boolean()?,
                    adc: m.required(2)?.uint32()?,
                    accuracy: Accuracy::read(m, 3)?,
                })
            }
            (Schema::Sar, 769 | 1031) => {
                let m = p()?;
                Data::Sar(Sar {
                    near: m.required(1)?.boolean()?,
                    data: m.get(2).map(Value::bytes).transpose()?,
                    accuracy: Accuracy::read(m, 3)?,
                })
            }
            (Schema::Hall, 770) => {
                let m = p()?;
                Data::Hall(m.required(1)?.boolean()?, Accuracy::read(m, 2)?)
            }
            (Schema::Motion, 772) => Data::Motion(p()?.required(1)?.uint32()?),
            (Schema::Orientation, 776) => Data::Orientation(p()?.required(1)?.int32()?),
            (Schema::Pedometer, 775 | 1028) => Data::Steps(p()?.required(1)?.uint32()?),
            (Schema::Presence, 928) => Data::Presence(p()?.required(1)?.uint32()?),
            (Schema::DeviceContext, 777) => Data::Context(DeviceContext::parse(p()?)?),
            (Schema::Gated, 772) if self.payload.is_empty() => Data::Ungated,
            (Schema::DeviceMode, 772) => Data::DeviceMode(DeviceModes(p()?)),
            (Schema::SignificantMotion, 772)
            | (Schema::PersistentMotion, 769)
            | (Schema::PersistentStationary, 770)
            | (Schema::Tilt, 774)
            | (Schema::OnTable, 800) => Data::Detected(schema),
            _ => Data::Opaque(self.payload),
        })
    }
}
