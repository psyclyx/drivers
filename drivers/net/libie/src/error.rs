//! The control queue's error vocabulary and how it reaches a driver's own
//! [`hw::Error`] (the pattern `intel-eth` uses for its shared protocols).
//!
//! The control queue runs inside a driver's control path, so its errors
//! *are* the driver's: an `Event::Waited` for a command in i40e reads
//! `i40e: wait AdminCommand …`, and `?` in the driver needs no conversion.
//! A driver opts in by mapping each value below onto a variant of its own
//! `errors!` vocabulary with three `From` impls (orphan rules forbid
//! `From<libie::Wait> for hw::Error<_>`, so the conversion is on the
//! driver's enums); its existing names stay:
//!
//! ```ignore
//! impl From<libie::Wait> for Wait {
//!     fn from(w: libie::Wait) -> Self {
//!         match w { libie::Wait::Command { opcode } => Self::AdminCommand { opcode } }
//!     }
//! }
//! impl From<libie::Invalid> for Invalid { /* one arm per variant */ }
//! impl From<libie::Fault> for Fault { /* … */ }
//! ```
//!
//! after which `Vocab: libie::Vocab` holds by the blanket impl and
//! [`ControlQueue<D, Vocab>`](crate::cq::ControlQueue) returns
//! `hw::Error<Vocab>`, which is the driver's `Error`.

use core::fmt;

use hw::RingError;
use hw::error::Vocabulary;

use crate::desc::AqRc;

/// What the control queue waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// Firmware to write a command back (`i40e_asq_done()`,
    /// `ice_sq_done()`: the head reaching the tail).
    Command {
        /// The command's opcode.
        opcode: u16,
    },
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Command { opcode } => write!(f, "admin command {opcode:#06x} write-back"),
        }
    }
}

/// Arguments the control queue rejects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A geometry the length registers cannot express (rings 2..=1023,
    /// buffers up to 4096 bytes, receive buffers non-empty); the larger
    /// ring length and buffer size.
    QueueGeometry {
        /// The longer ring.
        len: u16,
        /// The larger buffer.
        buf: u16,
    },
    /// A buffer is too small.
    BufferTooSmall {
        /// Bytes needed.
        need: usize,
        /// Bytes given.
        have: usize,
    },
    /// A buffer is misaligned.
    BufferMisaligned {
        /// The alignment required.
        align: u64,
    },
    /// A command buffer longer than the send queue's.
    CommandBuffer {
        /// Bytes asked for.
        len: usize,
        /// The send queue's buffer.
        max: usize,
    },
    /// Another command is in flight (the queue takes one at a time, as
    /// Linux's `asq_mutex`/`sq_lock` held across the wait do).
    CommandInFlight,
    /// The queue is not started.
    QueueDown,
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::QueueGeometry { len, buf } => {
                write!(
                    f,
                    "control queue of {len} descriptors with {buf}-byte buffers"
                )
            }
            Self::BufferTooSmall { need, have } => write!(f, "need {need} bytes, have {have}"),
            Self::BufferMisaligned { align } => write!(f, "buffer not {align}-byte aligned"),
            Self::CommandBuffer { len, max } => {
                write!(f, "command buffer of {len} bytes (at most {max})")
            }
            Self::CommandInFlight => f.write_str("a control queue command is already in flight"),
            Self::QueueDown => f.write_str("control queue not started"),
        }
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Self::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Self::BufferMisaligned { align },
        }
    }
}

/// Faults the device or its firmware reports through the control queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Firmware completed a command with an error (`sq_last_status`).
    Command {
        /// The command's opcode.
        opcode: u16,
        /// Firmware's return code.
        rc: AqRc,
    },
    /// Firmware flagged the queue critical (`ATQCRIT`/`ARQCRIT`) while a
    /// command timed out.
    Critical,
    /// A head register read beyond the ring ("head overrun").
    HeadOverrun {
        /// The head read.
        head: u32,
    },
    /// Every send slot is still held by firmware (abandoned commands it
    /// never finished; `-ENOSPC`, "queue is full").
    QueueFull,
    /// A ring base did not read back (`i40e_config_asq_regs()`,
    /// `ice_cfg_cq_regs()`).
    QueueConfig,
    /// A response longer than its buffer ("Return len > than buf len").
    ResponseTooLong {
        /// `datalen` firmware wrote.
        len: u16,
        /// The buffer sent.
        max: u16,
    },
    /// A receive-queue event carried `ERR` (`i40e_clean_arq_element()`,
    /// `ice_clean_rq_elem()`: `-EIO`, the element consumed).
    Event {
        /// The event's opcode.
        opcode: u16,
        /// Its return code.
        rc: AqRc,
    },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Command { opcode, rc } => write!(f, "admin command {opcode:#06x} failed: {rc}"),
            Self::Critical => f.write_str("control queue critical error"),
            Self::HeadOverrun { head } => write!(f, "control queue head {head} past the ring"),
            Self::QueueFull => f.write_str("control send queue full"),
            Self::QueueConfig => f.write_str("control queue base register did not read back"),
            Self::ResponseTooLong { len, max } => {
                write!(f, "response of {len} bytes for a {max}-byte buffer")
            }
            Self::Event { opcode, rc } => write!(f, "event {opcode:#06x} with error {rc}"),
        }
    }
}

/// A driver vocabulary the control queue can report in: one that takes
/// each of [`Wait`], [`Invalid`] and [`Fault`]. Implemented for every such
/// vocabulary; see the [module docs](self).
pub trait Vocab: Vocabulary<Wait: From<Wait>, Invalid: From<Invalid>, Fault: From<Fault>> {}

impl<V> Vocab for V
where
    V: Vocabulary,
    V::Wait: From<Wait>,
    V::Invalid: From<Invalid>,
    V::Fault: From<Fault>,
{
}

/// The driver's error for a shared fault.
#[inline]
pub(crate) fn fault<V: Vocab>(f: Fault) -> hw::Error<V> {
    hw::Error::Device(f.into())
}

/// The driver's error for a shared invalid argument.
#[inline]
pub(crate) fn invalid<V: Vocab>(i: Invalid) -> hw::Error<V> {
    hw::Error::Invalid(i.into())
}

/// The driver's label for a shared wait.
#[inline]
pub(crate) fn label<V: Vocab>(w: Wait) -> V::Wait {
    w.into()
}

impl hw::Label for Wait {
    const DEVICE: &'static str = crate::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Self::Command { .. } => "Command",
        }
    }
}

/// The vocabulary of a queue used on its own (tests, tools): libie's own
/// [`Wait`], [`Invalid`] and [`Fault`]. A driver uses its own.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Standalone {}

impl Vocabulary for Standalone {
    type Wait = Wait;
    type Invalid = Invalid;
    type Unsupported = hw::error::Never;
    type Fault = Fault;
}
