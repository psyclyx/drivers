//! # halos-vidc-hfi
//!
//! Qualcomm VIDC OX Host Firmware Interface. The packet layouts and
//! identifiers follow the Linux Qualcomm techpack video files
//! `msm/vidc/{vidc_hfi.h,vidc_hfi_helper.h,hfi_packetization.c,hfi_response_handler.c}`.
//!
//! ## Layers
//!
//! [`Command`] writes host requests, [`Message`] decodes replies and
//! events, [`ring`] checks queue arithmetic, [`queue`] moves entries
//! through the shared queues and [`extra`] handles the optional per-frame
//! metadata stream.
//!
//! ## Who owns what
//!
//! All words are numeric `u32` values on the host. Read and write them
//! little-endian on DMA. The caller supplies scratch slices and keeps
//! packet backing memory live until borrowed payloads are consumed.
//!
//! ## Lifecycle
//!
//! Issue system initialization, then open a session, configure properties,
//! register memory, load, start and queue buffers. Stop, release resources,
//! unregister memory and end to close. The owner handles errors and resets.
//!
//! ## Wiring it into a kernel
//!
//! [`ring::Ring`] computes split transfers and reserves one sentinel
//! dword. Cache maintenance, DMA bounds, fences and doorbells live in the
//! transport. Correlate responses to the active session before transferring
//! ownership of memory.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod command;
pub mod extra;
pub mod gen2;
mod ids;
mod message;
#[cfg(kani)]
mod proofs;
pub mod property;
pub mod queue;
pub mod ring;
mod sequence;
mod status;
pub use command::{Address, Cache, Command, Frame, Region, Registration};
pub use ids::{
    Action, Buffer, Codec, Color, Domain, EventId, Flags, Flush, MessageId, Opcode, Picture,
};
pub use message::{Compression, EmptyDone, Event, FillDone, Message, Payload, Properties, Report};
pub use sequence::{Dpb, Requirement, Requirements, Sequence};
pub use status::Status;

/// Diagnostic name.
pub const DEVICE: &str = "vidc-hfi";

/// Host command limit in bytes.
pub const COMMAND_BYTES: u32 = 1024;
/// Maximum received packet size in bytes.
pub const MESSAGE_BYTES: u32 = 12 * 1024;

/// HFI wire validation failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Missing header, impossible packet length, or incomplete data.
    Length,
    /// Invalid queue bounds or producer/consumer position.
    Ring,
    /// A checked write would exceed capacity.
    Space,
    /// A required field, enum or range is invalid.
    Value,
    /// Message, event or property type outside the understood subset.
    Unknown,
    /// A property or selection appears more than once.
    Duplicate,
}
/// HFI packet or ring result.
pub type Result<T> = core::result::Result<T, Error>;

/// Checked byte length to dword count conversion.
#[inline]
pub const fn packet_words(bytes: u32) -> Result<u32> {
    if bytes < 8 || bytes > MESSAGE_BYTES || bytes & 3 != 0 {
        Err(Error::Length)
    } else {
        Ok(bytes / 4)
    }
}
/// The same for a packet of the firmware. Its log lines have sizes that end
/// within a word, and like Linux `__read_queue` it counts only whole ones.
#[inline]
pub const fn message_words(bytes: u32) -> Result<u32> {
    packet_words(bytes & !3)
}

/// One length-checked packet, including its header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a>(&'a [u32]);
impl<'a> Packet<'a> {
    /// Require one complete packet with no trailing data.
    #[inline]
    pub fn parse(words: &'a [u32]) -> Result<Self> {
        if message_words(*words.first().ok_or(Error::Length)?)? as usize != words.len() {
            return Err(Error::Length);
        }
        Ok(Self(words))
    }
    /// Type word.
    #[inline]
    pub const fn code(self) -> u32 {
        self.0[1]
    }
    /// Entire packet.
    #[inline]
    pub const fn words(self) -> &'a [u32] {
        self.0
    }
    /// All words following the type.
    #[inline]
    pub fn data(self) -> &'a [u32] {
        &self.0[2..]
    }
}
