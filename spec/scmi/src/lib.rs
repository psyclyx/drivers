//! # halos-scmi
//!
//! The Arm System Control and Management Interface (SCMI): an operating
//! system asks a platform processor for clocks and performance with short
//! messages in shared memory.
//!
//! A message is a [`Header`] and a payload of little-endian words. This
//! crate packs headers, names the words of the shared memory
//! ([`shmem`]) and decodes the replies of the [`base`] and [`perf`]
//! protocols. It has no I/O: [`Firmware`] is the port of a vendor protocol,
//! which the driver of the channel implements. Payloads are `&[u32]` in CPU order.
//!
//! linux: drivers/firmware/arm_scmi/{common.h, driver.c, shmem.c, base.c,
//! perf.c}.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod base;
mod fast;
pub mod perf;
mod port;
#[cfg(kani)]
mod proofs;
pub mod shmem;
pub use fast::{Doorbell, FastChannel};
pub use port::Firmware;

/// Commands that every protocol has. linux: enum `scmi_common_cmd`.
pub mod common {
    /// Reply: [`Version`](super::Version).
    pub const VERSION: u8 = 0;
    /// Protocol attributes.
    pub const ATTRIBUTES: u8 = 1;
    /// Whether a message exists, and its attributes.
    pub const MESSAGE_ATTRIBUTES: u8 = 2;
    /// Bit of the message attributes: a fast channel exists.
    /// linux: `MSG_SUPPORTS_FASTCHANNEL`.
    pub const HAS_FAST_CHANNEL: u32 = 1;
}
/// Version of a protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version(pub u32);
impl Version {
    /// Major version. linux: `PROTOCOL_REV_MAJOR`.
    #[must_use]
    pub const fn major(self) -> u16 {
        (self.0 >> 16) as u16
    }
    /// Minor version.
    #[must_use]
    pub const fn minor(self) -> u16 {
        self.0 as u16
    }
}
/// What a message is. linux: `MSG_TYPE_*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// A command, or the reply to one.
    Command = 0,
    /// The later completion of an asynchronous command.
    Delayed = 2,
    /// An event that the platform reports.
    Notification = 3,
}
/// The header word of a message. linux: `pack_scmi_header()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Protocol number.
    pub protocol: u8,
    /// Message number within the protocol.
    pub message: u8,
    /// Kind of message.
    pub kind: Kind,
    /// Token that the reply repeats, below [`Header::TOKENS`].
    pub token: u16,
}
impl Header {
    /// Number of different tokens.
    pub const TOKENS: u16 = 1 << 10;
    /// A command. Upper bits of the token are dropped.
    #[must_use]
    pub const fn command(protocol: u8, message: u8, token: u16) -> Self {
        Self {
            protocol,
            message,
            kind: Kind::Command,
            token: token % Self::TOKENS,
        }
    }
    /// The word.
    #[must_use]
    pub const fn pack(self) -> u32 {
        self.message as u32
            | (self.kind as u32) << 8
            | (self.protocol as u32) << 10
            | ((self.token % Self::TOKENS) as u32) << 18
    }
    /// From the word. `None` for the unused kind.
    #[must_use]
    pub const fn unpack(word: u32) -> Option<Self> {
        let kind = match (word >> 8) & 3 {
            0 => Kind::Command,
            2 => Kind::Delayed,
            3 => Kind::Notification,
            _ => return None,
        };
        Some(Self {
            protocol: (word >> 10) as u8,
            message: word as u8,
            kind,
            token: (word >> 18) as u16 % Self::TOKENS,
        })
    }
}
/// Why the platform refused a command. linux: enum `scmi_error_codes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// Not supported.
    NotSupported,
    /// Invalid parameters.
    Parameters,
    /// Permission denied.
    Denied,
    /// No such entry.
    NotFound,
    /// Value out of range.
    Range,
    /// Busy.
    Busy,
    /// Communication error.
    Communication,
    /// Generic error.
    Generic,
    /// Hardware error.
    Hardware,
    /// Protocol error.
    Protocol,
    /// A code outside the standard.
    Other(i32),
}
impl Refusal {
    /// The status word of a reply. Zero is success.
    pub const fn check(status: u32) -> Result<(), Self> {
        Err(match status.cast_signed() {
            0 => return Ok(()),
            -1 => Self::NotSupported,
            -2 => Self::Parameters,
            -3 => Self::Denied,
            -4 => Self::NotFound,
            -5 => Self::Range,
            -6 => Self::Busy,
            -7 => Self::Communication,
            -8 => Self::Generic,
            -9 => Self::Hardware,
            -10 => Self::Protocol,
            other => Self::Other(other),
        })
    }
}
impl core::fmt::Display for Refusal {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NotSupported => "not supported",
            Self::Parameters => "invalid parameters",
            Self::Denied => "denied",
            Self::NotFound => "not found",
            Self::Range => "out of range",
            Self::Busy => "busy",
            Self::Communication => "communication error",
            Self::Generic => "generic error",
            Self::Hardware => "hardware error",
            Self::Protocol => "protocol error",
            Self::Other(code) => return write!(f, "status {code}"),
        })
    }
}
/// A name of up to 16 bytes, padded with zeros.
/// linux: `SCMI_SHORT_NAME_MAX_SIZE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name(pub [u8; 16]);
impl Name {
    /// From the four words of a payload.
    #[must_use]
    pub fn from_words(words: [u32; 4]) -> Self {
        let mut name = [0; 16];
        for (to, from) in name.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *to = from.to_le_bytes();
        }
        Self(name)
    }
    /// The bytes before the first zero.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        let end = self.0.iter().position(|b| *b == 0).unwrap_or(16);
        &self.0[..end]
    }
}
/// The first `N` words, or `None` if there are fewer.
fn front<const N: usize>(words: &[u32]) -> Option<[u32; N]> {
    words.first_chunk().copied()
}
const fn wide(low: u32, high: u32) -> u64 {
    low as u64 | (high as u64) << 32
}
