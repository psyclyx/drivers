//! UWB Controller Interface wire formats.
//!
//! [`Frame`] is one four-byte-header wire packet. [`Message`] is a
//! potentially fragmented command, response, notification or data
//! payload. [`Assembler`] stores partial messages in caller storage.
//!
//! Use [`Command`] for device or session control and [`Response`] to
//! verify the matching opcode before reading its status and payload.
//! [`Notice`] and [`data`] decode asynchronous traffic. [`ranging`]
//! iterates over typed ranging results and preserves vendor data.
//! [`session`] selects versioned layouts and tracks packet credits.
//! [`diagnostic`] borrows per-frame measurements after checking all sizes.
//!
//! Host-provided session material and application data remain in host
//! storage. Clear private buffers after use, including cancellation.
//!
//! References are AOSP `external/uwb/src/rust/uwb_uci_packets` and
//! Linux `qm35s/hsspi_uci.c`.

#![no_std]
#![forbid(unsafe_code)]

pub mod command;
pub mod data;
pub mod diagnostic;
pub mod frame;
#[cfg(kani)]
mod proofs;
pub mod ranging;
pub mod response;
pub mod session;
pub use command::{Command, Peer, Tlv};
pub use frame::{Assembler, Fragments, Frame, Frames, HEADER, Id, Kind, Message};
pub use response::{Notice, Reply, Response};

/// Wire or response error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Truncated packet or insufficient caller storage.
    Short,
    /// Invalid size, field count or trailing bytes.
    Length,
    /// Reserved bits or unknown representation.
    Field,
    /// Unexpected opcode, message type or fragment identity.
    Mismatch,
    /// Non-success controller response.
    Status(u8),
}
/// Result of a codec operation.
pub type Result<T> = core::result::Result<T, Error>;

#[derive(Clone, Copy)]
struct Cursor<'a>(&'a [u8]);
impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (p, rest) = self.0.split_at_checked(n).ok_or(Error::Short)?;
        self.0 = rest;
        Ok(p)
    }
    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        self.take(N)?.try_into().map_err(|_| Error::Short)
    }
    fn u8(&mut self) -> Result<u8> {
        Ok(self.array::<1>()?[0])
    }
    fn u16(&mut self) -> Result<u16> {
        self.array().map(u16::from_le_bytes)
    }
    fn u32(&mut self) -> Result<u32> {
        self.array().map(u32::from_le_bytes)
    }
    fn u64(&mut self) -> Result<u64> {
        self.array().map(u64::from_le_bytes)
    }
    fn finish(self) -> Result<()> {
        if self.0.is_empty() {
            Ok(())
        } else {
            Err(Error::Length)
        }
    }
}
