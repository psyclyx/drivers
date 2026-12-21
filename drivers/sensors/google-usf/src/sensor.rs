//! Sensor discovery, reporting policy and activity notifications.
use crate::{
    Binary32, Result,
    error::{ENVELOPE, decode},
};
use core::ffi::CStr;
use flatbuffers::{Builder, Field as F, Offset, Table};

/// A sensor server obtained by enumeration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sensor {
    /// Dynamic server handle.
    pub handle: u32,
    /// USF type reported in SensorInfo.
    pub kind: u32,
}

/// Descriptor returned by SensorInfo.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SensorInfo<'a> {
    /// Handle and type.
    pub sensor: Sensor,
    /// Instance within this type.
    pub index: u32,
    /// Firmware name.
    pub name: &'a CStr,
    /// Vendor name.
    pub vendor: &'a CStr,
    /// Registry node.
    pub path: Option<&'a CStr>,
    /// Maximum range.
    pub range: Binary32,
    /// Resolution.
    pub resolution: Binary32,
    /// Minimum sampling period.
    pub minimum_ns: u64,
    /// Maximum sampling period.
    pub maximum_ns: u64,
    /// Minimum period before clamping.
    pub unclamped_ns: u64,
    /// Reserved FIFO event count.
    pub reserved: u32,
    /// Maximum FIFO event count.
    pub capacity: u32,
    /// Firmware capability bit in slot 8.
    pub flag8: bool,
    /// Firmware capability bit in slot 13.
    pub flag13: bool,
}

pub(crate) fn string(t: Table<'_>, slot: u16) -> Result<&CStr> {
    CStr::from_bytes_with_nul(t.required_bytes(slot).map_err(decode)?).map_err(|_| ENVELOPE)
}
impl<'a> SensorInfo<'a> {
    /// Read the descriptor for the indicated handle. Name and vendor are
    /// vectors of bytes containing the NUL terminator, unlike FlatBuffers strings.
    pub fn parse(handle: u32, payload: &'a [u8]) -> Result<Self> {
        let t = Table::root(payload).map_err(decode)?;
        let sensor = Sensor {
            handle,
            kind: t.scalar(1, 0).map_err(decode)?,
        };
        if sensor.handle == 0 || sensor.kind == 0 {
            return Err(ENVELOPE);
        }
        Ok(Self {
            sensor,
            name: string(t, 0)?,
            vendor: string(t, 7)?,
            path: t
                .has(10)
                .map_err(decode)?
                .then(|| string(t, 10))
                .transpose()?,
            index: t.scalar(11, 0).map_err(decode)?,
            range: Binary32::from_bits(t.scalar(2, 0).map_err(decode)?),
            resolution: Binary32::from_bits(t.scalar(9, 0).map_err(decode)?),
            minimum_ns: t.scalar(3, 0).map_err(decode)?,
            maximum_ns: t.scalar(6, 0).map_err(decode)?,
            unclamped_ns: t.scalar(12, 0).map_err(decode)?,
            reserved: t.scalar(4, 0).map_err(decode)?,
            capacity: t.scalar(5, 0).map_err(decode)?,
            flag8: t.scalar(8, false).map_err(decode)?,
            flag13: t.scalar(13, false).map_err(decode)?,
        })
    }
}
/// USF report mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Periodic.
    Continuous = 1,
    /// Report changes.
    OnChange = 2,
    /// Single trigger.
    OneShot = 3,
    /// Count events.
    Count = 4,
}

/// StartSampling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sampling {
    /// Report mode.
    pub mode: Mode,
    /// Sampling period in nanoseconds.
    pub period_ns: u64,
    /// Maximum report latency in nanoseconds.
    pub latency_ns: u64,
    /// Request sample rate conversion.
    pub convert: bool,
    /// Do not activate an otherwise idle sensor.
    pub passive: bool,
    /// Deliver on the non-wake queue.
    pub non_wake: bool,
    /// Registered channel or zero for in-band delivery.
    pub channel: u32,
    /// Transform level.
    pub transform: u32,
    /// Caller token whose low word appears in reports.
    pub client: u64,
    /// Use the host clock domain after synchronization.
    pub host_time: bool,
    /// Request low-power memory.
    pub low_power: bool,
    /// Append bias terms.
    pub bias: bool,
    /// Skip the firmware minimum delay clamp.
    pub unclamped: bool,
}

impl Sampling {
    /// In-band delivery on a wake channel in sensor-core time. The caller
    /// supplies the reporting mode, token and sample period.
    pub const fn new(mode: Mode, client: u64, period_ns: u64) -> Self {
        Self {
            mode,
            client,
            period_ns,
            latency_ns: 0,
            convert: false,
            passive: false,
            non_wake: false,
            channel: 0,
            transform: 3,
            host_time: false,
            low_power: false,
            bias: false,
            unclamped: false,
        }
    }
    pub(crate) fn build(self, b: &mut Builder<'_>, id: u32) -> flatbuffers::Result<Offset> {
        let flag = |v| F::Bool(v).when(v);
        b.table(&[
            F::U32(self.mode as u32),
            F::U64(self.period_ns).when(self.period_ns != 0),
            F::U64(self.latency_ns).when(self.latency_ns != 0),
            flag(self.convert),
            flag(self.passive),
            flag(self.non_wake),
            F::U32(self.channel).when(self.channel != 0),
            F::Absent,
            F::Absent,
            F::U32(self.transform).when(self.transform != 3),
            F::U64(self.client).when(self.client != 0),
            flag(self.host_time),
            flag(self.low_power),
            flag(self.bias),
            flag(self.unclamped),
            F::U32(1),
            F::U32(id).when(id != 0),
        ])
    }
}
/// Sensor activity state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActivityState {
    /// No active reporter.
    Inactive,
    /// At least one active reporter.
    Active,
    /// State unavailable.
    Unknown,
    /// Firmware extension.
    Other(u32),
}

/// ReportSensorActive reply or subsequent state event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Activity {
    /// Dynamic sensor handle.
    pub handle: u32,
    /// Current state.
    pub state: ActivityState,
}

impl Activity {
    /// Decode the same payload for the initial reply and event updates.
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let t = Table::root(payload).map_err(decode)?;
        let handle = t.scalar(0, 0).map_err(decode)?;
        if handle == 0 {
            return Err(ENVELOPE);
        }
        let state = match t.scalar(1, 0).map_err(decode)? {
            0 => ActivityState::Inactive,
            1 => ActivityState::Active,
            2 => ActivityState::Unknown,
            x => ActivityState::Other(x),
        };
        Ok(Self { handle, state })
    }
}
