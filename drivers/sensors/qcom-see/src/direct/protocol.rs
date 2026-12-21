//! sns_direct_channel.proto messages. One direct service instance can
//! create multiple channels. Sensor stream IDs are local to a channel.
use crate::{
    Effect, Error, Invalid, Policy, Request, Result, Suid,
    error::{REQUEST, encode},
    request::Processor,
};
use protobuf::{Message, Writer};

/// Latency diagnostic message on a generic channel.
pub const LATENCY: u32 = 20;
/// Android direct-report records are always 104 bytes, little-endian.
pub const RECORD: usize = 104;

/// Format of the firmware-produced shared memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Format {
    /// Multiple streams tagged by positive Android sensor report tokens.
    Structured = 0,
    /// One sensor's native protocol. The platform supplies the reader
    /// for its firmware-specific memory layout.
    Generic = 1,
}

/// A dedicated host descriptor registered with this authenticated
/// process. The entire declared extent is writable by the hub.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buffer {
    /// Positive file descriptor in the DSP client's descriptor namespace.
    pub fd: i32,
    /// Negotiated size in bytes.
    pub bytes: u32,
    /// Data format.
    pub format: Format,
    /// Processor hosting the client.
    pub processor: Processor,
}

impl Buffer {
    /// Structured channel for an applications processor client.
    pub const fn structured(fd: i32, bytes: u32) -> Self {
        Self {
            fd,
            bytes,
            format: Format::Structured,
            processor: Processor::Apps,
        }
    }
    pub(super) fn validate(self) -> Result<()> {
        if self.fd <= 0
            || self.bytes == 0
            || self.format == Format::Structured && self.bytes < RECORD as u32
        {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        Ok(())
    }
    /// Encode a create request. Retain the descriptor for the full
    /// channel lifetime, including on any uncertain service outcome.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let mut w = Writer::new(dst);
        w.message(1, |w| {
            w.fixed32(1, self.fd.cast_unsigned())?;
            w.fixed32(2, self.bytes)
        })
        .map_err(encode)?;
        w.uint(2, self.format as u64).map_err(encode)?;
        w.uint(3, self.processor as u64).map_err(encode)?;
        Ok(w.len())
    }
}

/// Stream key. Calibration and resampling choices distinguish streams
/// of one physical sensor even on the same channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Id {
    /// Sensor to stream.
    pub suid: Suid,
    /// Ask the hub for automatically calibrated output.
    pub calibrated: bool,
    /// Permit resampling at up to twice the requested rate.
    pub resampled: bool,
}
impl Id {
    /// Use the protocol's defaults for calibration and resampling.
    pub const fn new(suid: Suid) -> Self {
        Self {
            suid,
            calibrated: true,
            resampled: true,
        }
    }
    fn write(self, w: &mut Writer<'_>, field: u32) -> protobuf::Result<()> {
        w.message(field, |w| {
            self.suid.encode(w, 1)?;
            w.boolean(2, self.calibrated)?;
            w.boolean(3, self.resampled)
        })
    }
}

/// Token and Android sensor type placed in each multiplexed event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Token {
    /// Positive handle, unique until all old reports are drained.
    pub handle: i32,
    /// Positive sensor type, including vendor extensions.
    pub kind: i32,
}
impl Token {
    pub(super) const fn valid(self) -> bool {
        self.handle > 0 && self.kind > 0
    }
}

/// An install or reconfiguration request. The direct service accepts
/// standard requests and omits sns_client-specific policy fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream<'a> {
    /// Sensor configuration.
    pub request: Request<'a>,
    /// Enable automatic calibration.
    pub calibrated: bool,
    /// Allow hub resampling.
    pub resampled: bool,
    /// Required on structured channels, omitted on generic channels.
    pub token: Option<Token>,
}
impl<'a> Stream<'a> {
    /// Start with protocol defaults for calibration and resampling.
    pub const fn new(request: Request<'a>, token: Option<Token>) -> Self {
        Self {
            request,
            calibrated: true,
            resampled: true,
            token,
        }
    }
    /// Complete key used to reconfigure or release this stream.
    pub const fn id(self) -> Id {
        Id {
            suid: self.request.suid,
            calibrated: self.calibrated,
            resampled: self.resampled,
        }
    }
    fn check(self, format: Format) -> Result<()> {
        self.request.validate()?;
        let p = self.request.policy;
        let standard = Policy {
            batching: p.batching,
            passive: p.passive,
            permissions: p.permissions,
            ..Policy::APPS
        };
        if p != standard
            || self.request.suid == Suid::DIRECTORY
            || self.request.command.effect() != Effect::Subscribe
        {
            return Err(REQUEST);
        }
        match (format, self.token) {
            (Format::Generic, None) => Ok(()),
            (Format::Structured, Some(t)) if t.valid() => Ok(()),
            _ => Err(REQUEST),
        }
    }
    fn write(self, w: &mut Writer<'_>) -> protobuf::Result<()> {
        w.fixed32(1, self.request.command.id())?;
        self.id().write(w, 2)?;
        w.message(3, |w| self.request.standard(w))?;
        if let Some(t) = self.token {
            w.message(4, |w| {
                w.fixed32(1, t.handle.cast_unsigned())?;
                w.fixed32(2, t.kind.cast_unsigned())
            })?;
        }
        Ok(())
    }
}

/// One choice of sns_direct_channel_config_msg.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change<'a> {
    /// Install a new stream or update its configuration.
    Set(Stream<'a>),
    /// Remove one previously configured stream.
    Remove(Id),
    /// Offset to add to each sample, in hub ticks. Negative values
    /// preserve their two's-complement fixed64 representation.
    Offset(i64),
}

impl Change<'_> {
    /// Encode the configuration for an already created channel.
    pub fn encode(self, format: Format, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        match self {
            Self::Set(s) => {
                s.check(format)?;
                w.message(100, |w| s.write(w))
            }
            Self::Remove(id) => {
                if id.suid == Suid::DIRECTORY {
                    return Err(REQUEST);
                }
                w.message(101, |w| id.write(w, 1))
            }
            Self::Offset(ticks) => w.message(102, |w| w.fixed64(1, ticks.cast_unsigned())),
        }
        .map_err(encode)?;
        Ok(w.len())
    }
}

/// Performance report from a generic direct channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Latency {
    /// Number of readings included.
    pub samples: u64,
    /// Timestamp of the slowest reading, in nanoseconds.
    pub slowest_ns: u64,
    /// Maximum write latency, in microseconds.
    pub maximum_us: u32,
    /// Average write latency, in microseconds.
    pub average_us: u32,
}
impl Latency {
    /// Decode an sns_generic_channel_latency_msg payload.
    pub fn parse(data: &[u8]) -> protobuf::Result<Self> {
        let m = Message::parse(data)?;
        Ok(Self {
            samples: m.required(1)?.fixed64()?,
            slowest_ns: m.required(2)?.fixed64()?,
            maximum_us: m.required(3)?.fixed32()?,
            average_us: m.required(4)?.fixed32()?,
        })
    }
}
