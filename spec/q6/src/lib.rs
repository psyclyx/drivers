//! Qualcomm Audio Voice Services payloads for APR.
//!
//! [`Command`] writes exactly one payload and describes the enclosing
//! APR route and reply. The caller owns the APR header, token allocation,
//! transport and response dispatch. All offsets and sizes are in bytes.
//! linux: techpack/audio/include/dsp/apr_audio-v2.h.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod adm;
pub mod afe;
pub mod asm;
pub mod avcs;
pub mod lsm;
pub mod memory;
mod parameter;
pub mod pcm;
#[cfg(kani)]
mod proofs;
mod tone;
pub use tone::Tone;
pub mod voice;
mod wire;
pub use parameter::{Get, Id, Layout, Parameter, Parameters, Set, Target, Values};
use wire::Writer;
/// Payload validation error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Output buffer too short.
    Short,
    /// Unexpected size or count.
    Length,
    /// Reserved or out of range field.
    Field,
    /// Invalid byte alignment.
    Alignment,
    /// Address overflow or incompatible memory region.
    Address,
    /// Invalid channel count or mapping.
    Channel,
    /// Unsupported audio format.
    Format,
    /// Payload incompatible with service version.
    Version,
    /// Invalid endpoint, session or stream identifier.
    Port,
    /// Invalid handle.
    Handle,
    /// Unknown opcode.
    Opcode,
}

/// Wire encoding and parsing result.
pub type Result<T> = core::result::Result<T, Error>;
/// AVCS service identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Service {
    /// Audio voice core service.
    Core = 3,
    /// Audio front end.
    Afe = 4,
    /// Audio stream manager.
    Asm = 7,
    /// Audio device manager.
    Adm = 8,
    /// Listen stream manager.
    Lsm = 13,
}

impl Service {
    /// Numeric service ID in both AVCS and the APR routing header.
    pub const fn id(self) -> u8 {
        self as u8
    }
}
/// Flow through the DSP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Host to DSP and physical sink.
    Playback,
    /// Physical source to DSP and host.
    Capture,
}

/// Expected asynchronous reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// APR basic result.
    Basic,
    /// Service-specific opcode on success or basic error on failure.
    Service(u32),
    /// Data event expected separately from control replies.
    Event(u32),
}

/// Metadata for one successfully written AVS payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encoded {
    /// Destination and source service.
    pub service: Service,
    /// Source port.
    pub source: u16,
    /// Destination port.
    pub destination: u16,
    /// APR command opcode.
    pub opcode: u32,
    /// Response contract.
    pub reply: Reply,
    /// Bytes written, excluding APR header.
    pub len: usize,
}

impl Encoded {
    const fn new(service: Service, opcode: u32, reply: Reply, len: usize) -> Self {
        Self {
            service,
            source: 0,
            destination: 0,
            opcode,
            reply,
            len,
        }
    }
    const fn ports(self, source: u16, destination: u16) -> Self {
        Self {
            source,
            destination,
            ..self
        }
    }
}
/// A complete APR audio payload, excluding the surrounding APR header.
/// On error no part of the output is suitable for transmission.
pub trait Command {
    /// Serialize the command and return its route and byte count.
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded>;
}
/// Extension payload for a caller-defined service command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Raw<'a> {
    /// AVS endpoint.
    pub service: Service,
    /// Source APR port.
    pub source: u16,
    /// Destination APR port.
    pub destination: u16,
    /// Extension opcode.
    pub opcode: u32,
    /// Response contract.
    pub reply: Reply,
    /// Exact opaque payload supplied by the caller.
    pub payload: &'a [u8],
}

impl Command for Raw<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        w.bytes(self.payload)?;
        Ok(Encoded::new(self.service, self.opcode, self.reply, w.len())
            .ports(self.source, self.destination))
    }
}
