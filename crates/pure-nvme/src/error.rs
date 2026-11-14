//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned so
//! the caller can decide between retrying, resetting the controller and
//! giving up; Linux makes those decisions in `nvme_timeout()`,
//! `nvme_should_reset()` and `nvme_reset_work()`, and the equivalent policy
//! helpers here live in [`crate::ctrl`].

use pure_hw::Timeout;

use crate::prp::PrpError;
use crate::wire::status::Status;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on the controller elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// `CSTS` read as all ones: the device is no longer answering on the
    /// bus (surprise removal, link down). Linux: `nvme_wait_ready()` checks
    /// `csts == ~0`, `nvme_pci_enable()` checks it before anything else.
    ControllerGone,
    /// `CSTS.CFS` is set: the controller declared a fatal error and must be
    /// reset. Linux: `nvme_should_reset()`.
    ControllerFatal {
        /// The `CSTS` value observed.
        csts: u32,
    },
    /// An admin command completed with a non-success status.
    Command {
        /// Opcode of the failed command.
        opcode: u8,
        /// The 15-bit status field (SCT, SC, CRD, M, DNR).
        status: Status,
    },
    /// A completion arrived whose command id or queue id matches nothing
    /// the driver has outstanding. Linux logs "invalid id %d completed on
    /// queue %d" (`nvme_handle_cqe()`); we surface it.
    UnexpectedCompletion {
        /// Command id from the completion entry.
        cid: u16,
        /// Submission queue id from the completion entry.
        sq_id: u16,
    },
    /// The controller advertises something this driver cannot work with.
    Unsupported(Unsupported),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The operation is not legal in the controller's current state.
    State {
        /// What the operation required.
        required: &'static str,
        /// The state the controller is in.
        actual: crate::ctrl::State,
    },
    /// Building a PRP list or SGL for a transfer failed.
    Prp(PrpError),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `CSTS.RDY` to become 1 after setting `CC.EN` (Linux: "initialisation").
    Ready,
    /// `CSTS.RDY` to become 0 after clearing `CC.EN` (Linux: "reset").
    NotReady,
    /// `CSTS.SHST` to report shutdown complete (Linux: "shutdown").
    ShutdownComplete,
    /// An admin command's completion entry.
    AdminCompletion {
        /// Opcode of the command that did not complete.
        opcode: u8,
    },
}

/// Controller properties this driver does not support.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The host page size is outside `CAP.MPSMIN..=CAP.MPSMAX`. Linux fails
    /// with "Minimum device page size too large for host" (`nvme_enable_ctrl`).
    PageSize {
        /// Host page shift (12 for 4 KiB).
        host_shift: u8,
        /// `CAP.MPSMIN` as a page shift.
        min_shift: u8,
        /// `CAP.MPSMAX` as a page shift.
        max_shift: u8,
    },
    /// Identify Controller says the controller cannot do 64-byte SQEs and
    /// 16-byte CQEs (`SQES`/`CQES` ranges exclude 6/4).
    QueueEntrySize {
        /// Identify `SQES` byte.
        sqes: u8,
        /// Identify `CQES` byte.
        cqes: u8,
    },
    /// `CAP.CSS` offers neither the NVM command set nor the CSI selector.
    CommandSet {
        /// Raw `CAP.CSS`.
        css: u8,
    },
    /// `CAP.NSSRS` is clear (or VS < 1.1): no NVM Subsystem Reset.
    SubsystemReset,
    /// The controller has the `IDENTIFY_CNS` quirk and the requested CNS is
    /// one it mishandles.
    IdentifyCns(u8),
    /// SGLs were requested but Identify `SGLS` says they are not supported.
    Sgl,
    /// `CAP.MQES` is smaller than the admin queue the caller supplied.
    QueueDepth {
        /// `CAP.MQES + 1`.
        max: u32,
    },
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as the spec requires.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A queue depth outside the allowed range.
    QueueDepth {
        /// Requested depth.
        depth: u32,
        /// Smallest allowed.
        min: u32,
        /// Largest allowed.
        max: u32,
    },
    /// Queue id 0 is the admin queue and cannot be an I/O queue.
    QueueId(u16),
    /// A page shift outside 12..=27 (`CC.MPS` is 4 bits).
    PageShift(u8),
    /// A transfer of zero bytes.
    EmptyTransfer,
    /// Too many LBAs for the 16-bit `NLB` field.
    BlockCount(u32),
    /// A DSM range count outside 1..=256.
    RangeCount(u32),
}

impl From<PrpError> for Error {
    fn from(e: PrpError) -> Self {
        Error::Prp(e)
    }
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for:?}"),
            Error::ControllerGone => f.write_str("controller not responding (CSTS reads all ones)"),
            Error::ControllerFatal { csts } => {
                write!(f, "controller fatal status (CSTS={csts:#x})")
            }
            Error::Command { opcode, status } => {
                write!(f, "command {opcode:#04x} failed: {}", status.name())
            }
            Error::UnexpectedCompletion { cid, sq_id } => {
                write!(f, "unexpected completion cid={cid} on sq {sq_id}")
            }
            Error::Unsupported(u) => write!(f, "unsupported controller property: {u:?}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::State { required, actual } => {
                write!(f, "controller is {actual:?}, operation requires {required}")
            }
            Error::Prp(p) => write!(f, "data pointer construction failed: {p:?}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::Ready => f.write_str("CSTS.RDY to set (initialisation)"),
            Wait::NotReady => f.write_str("CSTS.RDY to clear (reset)"),
            Wait::ShutdownComplete => f.write_str("CSTS.SHST = complete (shutdown)"),
            Wait::AdminCompletion { opcode } => {
                write!(f, "completion of admin command {opcode:#04x}")
            }
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::PageSize {
                host_shift,
                min_shift,
                max_shift,
            } => write!(
                f,
                "host page shift {host_shift} outside controller range {min_shift}..={max_shift}"
            ),
            Unsupported::QueueEntrySize { sqes, cqes } => {
                write!(
                    f,
                    "controller cannot use 64/16-byte queue entries (SQES={sqes:#x}, CQES={cqes:#x})"
                )
            }
            Unsupported::CommandSet { css } => {
                write!(f, "no usable command set (CAP.CSS={css:#x})")
            }
            Unsupported::SubsystemReset => f.write_str("NVM subsystem reset not supported"),
            Unsupported::IdentifyCns(cns) => {
                write!(f, "Identify CNS {cns:#x} broken on this controller")
            }
            Unsupported::Sgl => f.write_str("SGLs not supported by the controller"),
            Unsupported::QueueDepth { max } => {
                write!(f, "queue depth above controller maximum {max}")
            }
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Invalid::BufferMisaligned { align } => write!(f, "buffer not {align}-byte aligned"),
            Invalid::QueueDepth { depth, min, max } => {
                write!(f, "queue depth {depth} outside {min}..={max}")
            }
            Invalid::QueueId(q) => write!(f, "invalid I/O queue id {q}"),
            Invalid::PageShift(s) => write!(f, "page shift {s} outside 12..=27"),
            Invalid::EmptyTransfer => f.write_str("transfer has no bytes"),
            Invalid::BlockCount(n) => write!(f, "block count {n} outside 1..=65536"),
            Invalid::RangeCount(n) => write!(f, "range count {n} outside 1..=256"),
        }
    }
}
