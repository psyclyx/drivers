//! AudioReach (signal processing framework) messages.
//!
//! The host describes a use case as a [`graph`] of modules in containers
//! and sub-graphs. The audio process manager ([`apm`]) opens and runs it.
//! Modules take [`param`] values. A shared memory endpoint exchanges
//! [`data`] buffers with the host. The proxy resource manager ([`prm`])
//! grants LPASS clocks and hardware votes.
//!
//! Every message implements [`Command`]: it writes its payload and names
//! its destination port, opcode and the [`Reply`] that completes it. The
//! `gpr` crate owns the envelope.
//!
//! linux: sound/soc/qcom/qdsp6/{audioreach.h,audioreach.c,q6apm.c,q6prm.c}
//! and audio-kernel dsp/{spf-core.c,audio_prm.c}, include/dsp/audio_prm.h.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod apm;
pub mod data;
pub mod graph;
pub mod media;
pub mod param;
pub mod prm;
#[cfg(kani)]
mod proofs;
pub mod remote;
mod wire;

/// Static module instances on the DSP, used as destination ports.
pub mod module {
    /// Audio process manager.
    pub const APM: u32 = 1;
    /// Proxy resource manager.
    pub const PRM: u32 = 2;
    /// Audio module data base.
    pub const AMDB: u32 = 3;
    /// Voice call process manager.
    pub const VCPM: u32 = 4;
}

/// Invalid request or malformed response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Destination storage too short.
    Space,
    /// Count, size or address out of range.
    Range,
    /// Unsupported media format or channel map.
    Format,
    /// Zero or reused instance, container or sub-graph identifier.
    Identifier,
    /// Connection to an absent module or port.
    Connection,
    /// Response shorter than its fixed part.
    Short,
}
/// Result with [`Error`].
pub type Result<T> = core::result::Result<T, Error>;
/// The message that completes a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// Basic response with a status word.
    Basic,
    /// Response with this opcode.
    Specific(u32),
    /// No response in order. Data commands complete by token.
    Data,
}
/// Destination and size of an encoded payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encoded {
    /// Module instance on the DSP.
    pub destination: u32,
    /// Message GUID.
    pub opcode: u32,
    /// Payload bytes.
    pub len: usize,
    /// Completing message.
    pub reply: Reply,
}
/// A request to the DSP.
pub trait Command {
    /// Write the payload into `out`. On error the contents of `out` are
    /// unspecified and must not be sent.
    fn encode(&self, out: &mut [u8]) -> Result<Encoded>;
}
impl<C: Command + ?Sized> Command for &C {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        (**self).encode(out)
    }
}
