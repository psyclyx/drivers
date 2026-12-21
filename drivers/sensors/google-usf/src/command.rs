//! Server discovery, typed requests and checked replies.
use crate::{
    Activity, ClockPair, DisplayInfo, Error, Fault, Lane, Result, Sampling, Sensor, SensorInfo,
    Subscription,
    error::{ENVELOPE, REQUEST, decode},
    registry::{Properties, Property},
    wire::{self, Key, MANAGER},
};
use core::ffi::CStr;
use flatbuffers::{Builder, Field as F, Offset, Table, Vector};

/// Raw lookup bytes, transmitted without UUID byte swapping.
pub type Uuid = [u8; 16];
/// Server UUIDs from the USF service directory.
pub mod uuid {
    use super::Uuid;
    /// Sensor manager.
    pub const SENSORS: Uuid = 0x6b31_cbf0_744a_14a1_d4e8_ae8a_3e09_fc4d_u128.to_be_bytes();
    /// Registry.
    pub const REGISTRY: Uuid = 0xd76a_14cc_264d_eea1_c640_6f8b_4616_82c0_u128.to_be_bytes();
    /// Time synchronization.
    pub const TIME: Uuid = 0x8bb8_1b18_254c_299f_0a45_deb4_d8cb_c541_u128.to_be_bytes();
    /// Statistics.
    pub const STATS: Uuid = 0xcf79_f8ea_ee43_4740_5352_20b6_b973_febf_u128.to_be_bytes();
    /// Display updates.
    pub const DISPLAY: Uuid = 0xa88e_c624_1040_2aed_cab9_a5aa_d6a2_eed2_u128.to_be_bytes();
}
/// Parameters to load a caller-owned registry script.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Script<'a> {
    /// Script bytes as expected by the firmware, including any terminator.
    pub bytes: &'a [u8],
    /// Device filter input.
    pub cdt: u32,
    /// Main board filter input.
    pub mlb: u32,
}
/// One operation. Handles are discovered at runtime. `Start` and
/// `Change` both use StartSampling, with different slot 16 values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Resolve a service using the fixed server manager.
    Lookup(Uuid),
    /// Check transport integrity against any server.
    Echo(u32, &'a [u8]),
    /// Enumerate sensor handles on a sensor manager.
    List(u32),
    /// Query a sensor descriptor.
    Info(u32),
    /// Allocate a new reporter.
    Start(Sensor, Sampling),
    /// Replace a reporter's configuration.
    Change(Subscription, Sampling),
    /// Release a live reporter.
    Stop(Subscription),
    /// Request sensor activity and subsequent state updates.
    Active(u32),
    /// Read the registry node at the given path.
    Registry(u32, &'a CStr),
    /// Set properties at the given registry path.
    Set(u32, &'a CStr, &'a [Property<'a>]),
    /// Load a registry script, fragmenting if needed.
    Load(u32, Script<'a>),
    /// Read the hub clock.
    Time(u32),
    /// Update the hub's host time mapping.
    Sync(u32, ClockPair),
    /// Send panel telemetry to the display server.
    Display(u32, DisplayInfo),
    /// Additional server operation with an optional raw payload.
    /// Reporter mutation is reserved for the managed operations.
    Extension {
        /// Target server.
        server: u32,
        /// Server-specific operation.
        opcode: u32,
        /// Nested request bytes.
        payload: Option<&'a [u8]>,
    },
}
impl Command<'_> {
    /// Preferred channel on a paired connection. A new or reconfigured
    /// reporter follows the sampling wake policy. Stop follows the
    /// channel that owns the acknowledged reporter.
    pub const fn lane(self) -> Lane {
        match self {
            Self::Start(_, cfg) | Self::Change(_, cfg) if cfg.non_wake => Lane::NonWake,
            Self::Stop(s) => s.lane(),
            _ => Lane::Wake,
        }
    }
    /// Server handle.
    pub const fn server(self) -> u32 {
        match self {
            Self::Lookup(_) => MANAGER,
            Self::Echo(h, _)
            | Self::List(h)
            | Self::Info(h)
            | Self::Active(h)
            | Self::Registry(h, _)
            | Self::Set(h, ..)
            | Self::Load(h, _)
            | Self::Time(h)
            | Self::Sync(h, _)
            | Self::Display(h, _) => h,
            Self::Start(sensor, _) => sensor.handle,
            Self::Change(s, _) | Self::Stop(s) => s.sensor().handle,
            Self::Extension { server, .. } => server,
        }
    }
    /// Server message number.
    pub const fn opcode(self) -> u32 {
        match self {
            Self::Lookup(_) => 3,
            Self::Echo(..) => 1,
            Self::List(_) => 5,
            Self::Info(_) => 4,
            Self::Start(..) | Self::Change(..) => 8,
            Self::Stop(_) => 9,
            Self::Active(_) => 37,
            Self::Registry(..) => 21,
            Self::Set(..) => 22,
            Self::Load(..) => 24,
            Self::Time(_) => 25,
            Self::Sync(..) => 11,
            Self::Display(..) => 1001,
            Self::Extension { opcode, .. } => opcode,
        }
    }
    /// Build the full outgoing frame. Subscription validation is performed
    /// by the controller before it publishes any part of the message.
    pub fn encode(self, request: u32, dst: &mut [u8]) -> Result<usize> {
        match self {
            Self::Extension { opcode: 8..=10, .. } | Self::Set(_, _, []) => return Err(REQUEST),
            Self::Start(sensor, _) if sensor.kind == 0 || sensor.kind > u32::from(u16::MAX) => {
                return Err(REQUEST);
            }
            Self::Display(_, d) if !d.luma.is_finite() || !d.leakage.is_finite() => {
                return Err(REQUEST);
            }

            Self::Load(_, s) if s.bytes.is_empty() => return Err(REQUEST),
            _ => {}
        }
        wire::request(
            dst,
            Key {
                opcode: self.opcode(),
                request,
            },
            self.server(),
            |b| match self {
                Self::List(_) | Self::Info(_) | Self::Time(_) | Self::Active(_) => Ok(None),
                Self::Extension { payload, .. } => payload.map(|data| b.bytes(data)).transpose(),
                _ => b.nested(|b| self.build(b)).map(Some),
            },
        )
    }
    fn build(self, b: &mut Builder<'_>) -> flatbuffers::Result<Offset> {
        match self {
            Self::Echo(_, bytes) => blob(b, bytes),
            Self::Lookup(uuid) => blob(b, &uuid),
            Self::Start(_, sampling) => sampling.build(b, 0),
            Self::Change(subscription, sampling) => sampling.build(b, subscription.id()),
            Self::Stop(subscription) => b.table(&[F::U32(subscription.id())]),
            Self::Registry(_, path) => blob(b, path.to_bytes_with_nul()),
            Self::Set(_, path, properties) => {
                let path = b.bytes(path.to_bytes_with_nul())?;
                let entries = b.tables(properties, |item, p| p.write(item))?;
                b.table(&[path.into(), entries.into()])
            }
            Self::Load(_, s) => {
                let data = b.bytes(s.bytes)?;
                b.table(&[data.into(), F::U32(s.cdt), F::U32(s.mlb)])
            }
            Self::Sync(_, p) => b.table(&[F::U64(p.host_ns), F::U64(p.hub_ns)]),
            Self::Display(_, info) => info.build(b),
            _ => Err(flatbuffers::Error::Missing),
        }
    }
}
fn blob(b: &mut Builder<'_>, bytes: &[u8]) -> flatbuffers::Result<Offset> {
    let data = b.bytes(bytes)?;
    b.table(&[data.into()])
}

/// Borrowed sensor handle list. An omitted vector represents an empty list.
#[derive(Clone, Copy, Debug)]
pub struct List<'a>(Option<Vector<'a, u32>>);
impl<'a> List<'a> {
    /// Number of advertised sensor handles.
    pub fn len(self) -> usize {
        self.0.map_or(0, Vector::len)
    }
    /// Whether enumeration returned no sensors.
    pub fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Decode one sensor handle.
    pub fn get(self, index: usize) -> Result<u32> {
        let h = self.0.ok_or(ENVELOPE)?.get(index).map_err(decode)?;
        if h == 0 {
            return Err(ENVELOPE);
        }
        Ok(h)
    }
    /// Iterate sensor handles in discovery order.
    pub fn handles(self) -> impl ExactSizeIterator<Item = Result<u32>> + 'a {
        (0..self.len()).map(move |i| self.get(i))
    }
}
/// Validated transaction result. Borrowed fields use the reply storage
/// until the controller is mutably borrowed again.
#[derive(Clone, Copy, Debug)]
pub enum Answer<'a> {
    /// Successful command without return data.
    Ack,
    /// Resolved server handle.
    Server(u32),
    /// Echoed bytes.
    Echo(&'a [u8]),
    /// Sensor list.
    List(List<'a>),
    /// Discovered sensor descriptor.
    Info(SensorInfo<'a>),
    /// Current registry node.
    Registry(Properties<'a>),
    /// Hub timestamp in nanoseconds.
    Time(u64),
    /// New or changed subscription. Discard the old token on change.
    Sampling(Subscription),
    /// Current sensor activity.
    Active(Activity),
    /// Extension-specific reply bytes.
    Extension(Option<&'a [u8]>),
}
pub(crate) fn word(bytes: Option<&[u8]>) -> Result<u32> {
    let value = Table::root(bytes.ok_or(ENVELOPE)?)
        .map_err(decode)?
        .scalar(0, 0)
        .map_err(decode)?;
    if value == 0 {
        return Err(ENVELOPE);
    }
    Ok(value)
}
pub(crate) fn answer(opcode: u32, server: u32, payload: Option<&[u8]>) -> Result<Answer<'_>> {
    let data = || payload.ok_or(ENVELOPE);
    let root = || Table::root(data()?).map_err(decode);
    match opcode {
        1 => Ok(Answer::Echo(root()?.required_bytes(0).map_err(decode)?)),
        3 => word(payload).map(Answer::Server),
        4 => SensorInfo::parse(server, data()?).map(Answer::Info),
        5 => Ok(Answer::List(List(root()?.vector(0).map_err(decode)?))),
        21 => Properties::parse(data()?).map(Answer::Registry),
        25 => Ok(Answer::Time(root()?.scalar(0, 0).map_err(decode)?)),
        37 => {
            let state = Activity::parse(data()?)?;
            if state.handle != server {
                return Err(ENVELOPE);
            }
            Ok(Answer::Active(state))
        }
        9 | 11 | 22 | 24 | 1001 => Ok(Answer::Ack),
        _ => Err(Error::Device(Fault::Envelope)),
    }
}
