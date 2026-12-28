//! Second-generation packets, spoken by the Iris cores.
//!
//! The queues did not change, so [`crate::ring`] serves both generations.
//! A message is now an eight-word header followed by a number of packets,
//! and every packet carries its own size, port and payload type. Session
//! properties, buffers and replies share that one form.
//!
//! linux: `hfi_command.h`, `hfi_property.h`, `hfi_packet.c`,
//! `venus_hfi_response.c`.
use crate::{Error, Result};

mod buffer;
pub mod id;
mod read;
mod sequence;
mod write;
pub use buffer::{Buffer, Kind};
pub use read::{Class, Content, Message, Packet, Packets};
pub use sequence::{Crop, Sequence};
pub use write::{Payload, Request, Writer};

/// Words in the header of a message and in the header of each packet.
pub const HEADER: usize = 8;
/// Largest message the host accepts, `VIDC_IFACEQ_VAR_HUGE_PKT_SIZE`.
pub const MESSAGE_BYTES: u32 = 4096;

/// Side of the codec a packet addresses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum Port {
    /// The session as a whole.
    #[default]
    None = 0,
    /// Compressed stream.
    Bitstream = 1,
    /// Decoded or source pictures.
    Raw = 2,
}
impl Port {
    pub(crate) const fn from_raw(raw: u32) -> Result<Self> {
        Ok(match raw {
            0 => Self::None,
            1 => Self::Bitstream,
            2 => Self::Raw,
            _ => return Err(Error::Value),
        })
    }
}

/// Bits the host sets in a packet.
pub mod host {
    /// Raise an interrupt for the reply.
    pub const INTERRUPT: u32 = 1;
    /// Reply even when nothing changed.
    pub const RESPONSE: u32 = 2;
    /// Process the packet after a session error too.
    pub const KEEP: u32 = 4;
    /// Return the value of a property.
    pub const GET: u32 = 8;
}
/// Bits the firmware sets in a packet.
pub mod firmware {
    /// The request took effect.
    pub const SUCCESS: u32 = 1;
    /// Status only.
    pub const INFORMATION: u32 = 2;
    /// The session cannot continue.
    pub const SESSION_ERROR: u32 = 4;
    /// The core cannot continue.
    pub const SYSTEM_ERROR: u32 = 8;
}

/// Bitstream policy of the encoder, `HFI_PROP_RATE_CONTROL`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum RateControl {
    /// Variable rate and constant frame rate.
    #[default]
    Variable = 0,
    /// Constant rate and constant frame rate.
    Constant = 1,
    /// Constant quality.
    Quality = 2,
    /// Fixed quantizers.
    Off = 3,
    /// Constant rate that may drop frames.
    Dropping = 4,
    /// No loss.
    Lossless = 5,
}
