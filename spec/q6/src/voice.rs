//! Common Voice Driver (CVD) services on ADSP APR.
//!
//! All commands use packed little-endian fields, including odd byte
//! sizes. Pass the exact payload length to APR. A successful creation
//! reports its new session handle in the response source *port*. An
//! MVM physical mapping returns its handle in the payload instead.
//!
//! Use [`Command::write`] to build requests and [`Event::parse`] for
//! unsolicited service notifications. Service IDs below target ADSP.
mod command;
mod device;
mod event;
mod focus;
pub mod id;
mod media;
mod memory;
pub mod opcode;
mod pcm;
pub use crate::Tone;
use crate::{Error, Result};
pub use command::{Command, Reply, Route};
pub use device::{Device, Format, Path, Property};
pub use event::{Event, Signal};
pub use focus::{Activity, Focus, Neural};
pub use media::{Codec, Control, Frame, Packet, Rate, Recording, Timing};
pub use memory::{Access, Area, Calibration, Exchange, Map, Registration};
pub use pcm::{Buffers, Notification, Tap, Transfer};
/// ADSP voice service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Service {
    /// Multimode voice manager (MVM).
    Manager = 9,
    /// Vocoder stream (CVS).
    Stream = 10,
    /// Voice processor (CVP).
    Processor = 11,
}

impl Service {
    /// Decode one APR ADSP service field.
    pub const fn parse(id: u8) -> Result<Self> {
        match id {
            9 => Ok(Self::Manager),
            10 => Ok(Self::Stream),
            11 => Ok(Self::Processor),
            _ => Err(Error::Opcode),
        }
    }
}
/// Vocoder or processing graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// CVS.
    Stream,
    /// CVP.
    Processor,
}

impl Target {
    /// Service for this graph.
    pub const fn service(self) -> Service {
        match self {
            Self::Stream => Service::Stream,
            Self::Processor => Service::Processor,
        }
    }
}
/// CVD path direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Direction {
    /// Transmit to network.
    Tx = 0,
    /// Receive from network.
    Rx = 1,
}

/// Teleprinter mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Tty {
    /// Disabled.
    Off = 0,
    /// Hearing carry over.
    Hco = 1,
    /// Voice carry over.
    Vco = 2,
    /// Full TTY.
    Full = 3,
}

/// Requested MVM call state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Start or resume.
    Running,
    /// Standby.
    Standby,
    /// Pause voice processing.
    Paused,
    /// Stop.
    Stopped,
}

/// CVD feature level reported by MVM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Version {
    /// Original V2 graph creation.
    Legacy = 0,
    /// CVD 2.1.
    V21,
    /// CVD 2.2 with explicit topology commit.
    V22,
    /// CVD 2.3 with endpoint media formats.
    V23,
    /// CVD 2.4.
    V24,
}

impl Version {
    /// Parse a response up to its first NUL. Unrecognized revisions
    /// require an explicit caller decision about backward compatibility.
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let name = payload.split(|&c| c == 0).next().ok_or(Error::Version)?;
        match name {
            b"0.0" => Ok(Self::Legacy),
            b"2.1" => Ok(Self::V21),
            b"2.2" => Ok(Self::V22),
            b"2.3" => Ok(Self::V23),
            b"2.4" => Ok(Self::V24),
            _ => Err(Error::Version),
        }
    }
    /// Header-only topology commit follows V3 device setup.
    pub const fn commit(self) -> bool {
        matches!(self, Self::V22 | Self::V23 | Self::V24)
    }
    /// Explicit endpoint information is supported.
    pub const fn endpoints(self) -> bool {
        matches!(self, Self::V23 | Self::V24)
    }
}
