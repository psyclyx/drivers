//! Samsung CPIF shared-memory modem transport.
//!
//! [`frame`] handles SIT and SIPC5 link frames, including padding and
//! both length formats. [`Plan`] validates a complete transmission
//! before a ring cursor advances. [`Assembler`] holds partial payloads
//! in caller storage. [`mailbox`] describes the shared IRQ word.
//!
//! linux: `radio/samsung/s5400/include/{exynos_ipc,sipc5}.h`,
//! `link_device_memory.h`, `modem_io_device.c` and `ipc_io_device.c`.
#![no_std]
#![forbid(unsafe_code)]

pub mod channel;
pub mod frame;
pub mod mailbox;
pub mod pktproc;
#[cfg(kani)]
mod proofs;
pub use channel::{Kind, Mode, Protocol};
pub use frame::{Alignment, Assembler, Control, Frame, Header, Layout, Plan, Sequence};
pub use mailbox::{Command, Flags, Interrupt};

/// Wire format error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Truncated header, body or destination.
    Short,
    /// Invalid, excessive or arithmetically unrepresentable size.
    Length,
    /// Incorrect sync word.
    Sync,
    /// Invalid control or reserved bits.
    Field,
    /// Invalid channel identifier.
    Channel,
    /// Fragment order or identity mismatch.
    Fragment,
}
/// Codec result.
pub type Result<T> = core::result::Result<T, Error>;
