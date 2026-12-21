//! Listen stream manager for voice activity and keyword detection.
//!
//! A session uses its repeated ID as the APR port. Memory commands use
//! local port zero and a session-specific remote port. For addresses
//! and reply type use [`Request::encode`] via [`crate::Command`].
//! [`Session::token`] preserves the downstream token convention.
//!
//! linux: techpack/audio/{include/dsp/q6lsm.h,dsp/q6lsm.c} and
//! asoc/msm-lsm-client.c.
mod event;
pub mod id;
pub mod opcode;
mod parameter;
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    memory::{External, Handle, Map, Pool, Region, Unmap},
    wire::{Writer, length32},
};
pub use event::{Detection, Event, ReadDone, Status};
use opcode as op;
pub use parameter::{Get, Layout, Media, Mode, Property, Record, Value};
/// LSM session number in the inclusive range one through eight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session(u8);
impl Session {
    /// Maximum number of sessions on one service.
    pub const COUNT: u8 = 8;
    /// Validate a caller-selected session.
    pub const fn new(id: u8) -> Result<Self> {
        if id == 0 || id > Self::COUNT {
            Err(Error::Port)
        } else {
            Ok(Self(id))
        }
    }
    /// Recover the session from a repeated application port.
    pub const fn from_port(port: u16) -> Result<Self> {
        let [lo, hi] = port.to_le_bytes();
        if lo == hi {
            Self::new(lo)
        } else {
            Err(Error::Port)
        }
    }
    /// One-based identifier.
    pub const fn id(self) -> u8 {
        self.0
    }
    /// Local and remote port of regular requests.
    pub const fn port(self) -> u16 {
        u16::from_le_bytes([self.0, self.0])
    }
    /// Encode a token with a caller-controlled upper sequence. Sequence
    /// zero is the Linux convention. Map and unmap use the high byte of
    /// the low word for the session ID.
    pub const fn token(self, sequence: u16, memory: bool) -> u32 {
        ((sequence as u32) << 16) | ((self.0 as u32) << if memory { 8 } else { 0 })
    }
}
/// One detection stage in an OPEN_TX_V3 request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stage {
    /// Topology ID.
    pub topology: u32,
    /// Request low-power island execution.
    pub island: bool,
}

/// Listen session flavor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Open<'a> {
    /// Original 16 kHz voice wakeup application v2.
    Wakeup,
    /// Single topology.
    Topology(u32),
    /// One or two stages with independent island selection.
    Stages(&'a [Stage]),
}

impl Open<'_> {
    /// Number of stages for a validated configuration.
    pub const fn count(self) -> usize {
        match self {
            Self::Stages(s) => s.len(),
            _ => 1,
        }
    }
    fn write(self, w: &mut Writer<'_>) -> Result<u32> {
        match self {
            Self::Wakeup => {
                w.u16(2)?;
                w.u16(0)?;
                w.u32(16_000)?;
                Ok(op::OPEN)
            }
            Self::Topology(id) => {
                w.u32(id)?;
                Ok(op::OPEN_V2)
            }
            Self::Stages(stages) => {
                if !(1..=2).contains(&stages.len()) {
                    return Err(Error::Length);
                }
                w.u32(length32(stages.len())?)?;
                for stage in stages {
                    w.u32(stage.topology)?;
                    w.u32(u32::from(stage.island))?;
                }
                Ok(op::OPEN_V3)
            }
        }
    }
}
/// One LSM command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action<'a> {
    /// Map one contiguous whole-page allocation.
    Map(Region),
    /// Release a previously mapped region.
    Unmap(Handle),
    /// Install custom topologies on the global LSM port.
    Topologies(External),
    /// Create one transmit session.
    Open(Open<'a>),
    /// Release the transmit session.
    Close,
    /// Register a raw wakeup sound model.
    Register(External),
    /// Deregister the raw wakeup sound model.
    Deregister,
    /// Supply module parameters.
    Set(Layout, Value<'a>),
    /// Read one module parameter.
    Get(Get),
    /// Start listening.
    Start,
    /// Stop listening.
    Stop,
    /// End look-ahead buffering.
    EndBuffer,
    /// Transfer buffered audio to the host.
    Read(External),
}

impl Action<'_> {
    /// True for a command routed via the memory mapping port.
    pub const fn memory(self) -> bool {
        matches!(self, Self::Map(_) | Self::Unmap(_))
    }
}
/// Session-addressed LSM command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Target session.
    pub session: Session,
    /// Requested operation.
    pub action: Action<'a>,
}

impl Command for Request<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let svc = Service::Lsm;
        let port = self.session.port();
        let memory_port = u16::from(self.session.id());
        let mut reply = Reply::Basic;
        let mut target = port;
        let mut w = Writer::new(dst);
        let opcode = match self.action {
            Action::Map(region) => {
                return Ok(Map {
                    service: svc,
                    pool: Pool::Shared,
                    virtual_address: false,
                    regions: &[region],
                }
                .encode(dst)?
                .ports(0, memory_port));
            }
            Action::Unmap(handle) => {
                if handle.service() != svc {
                    return Err(Error::Handle);
                }
                return Ok(Unmap { handle }.encode(dst)?.ports(0, memory_port));
            }
            Action::Open(open) => open.write(&mut w)?,
            Action::Close => op::CLOSE,
            Action::Start => op::START,
            Action::Stop => op::STOP,
            Action::EndBuffer => op::END_BUFFER,
            Action::Deregister => op::DEREGISTER,
            Action::Register(a) => {
                w.u32(a.data.bytes)?;
                a.write(svc, &mut w)?;
                op::REGISTER
            }
            Action::Topologies(a) => {
                a.write(svc, &mut w)?;
                w.u32(a.data.bytes)?;
                target = 0;
                op::ADD
            }
            Action::Read(a) => {
                a.write(svc, &mut w)?;
                w.u32(a.data.bytes)?;
                reply = Reply::Event(op::READ_DONE);
                op::READ
            }
            Action::Set(layout, v) => {
                v.write(layout, &mut w)?;
                layout.opcode()
            }
            Action::Get(q) => {
                let (op, rsp) = q.write(&mut w)?;
                reply = Reply::Service(rsp);
                op
            }
        };
        Ok(Encoded::new(svc, opcode, reply, w.len()).ports(port, target))
    }
}
