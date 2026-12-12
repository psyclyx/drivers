//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned so
//! the caller can decide between retrying, resetting the controller and
//! giving up; Linux makes those decisions in `nvme_timeout()`,
//! `nvme_should_reset()` and `nvme_reset_work()`, and the equivalent policy
//! helpers here live in [`crate::ctrl`].
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout`
//! (a [`Wait`] that elapsed), `Gone` (`CSTS` read all ones: Linux
//! `nvme_wait_ready()` checks `csts == ~0`), `Invalid`, `Unsupported` and
//! `Device` (a [`Fault`] the controller reported).

use hw::RingError;

use crate::ctrl::State;
use crate::prp::PrpError;
use nvme_spec::Status;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `CSTS.RDY` to become 1 after setting `CC.EN` (Linux: "initialisation").
        Ready => "CSTS.RDY to set (initialisation)",
        /// `CSTS.RDY` to become 0 after clearing `CC.EN` (Linux: "reset").
        NotReady => "CSTS.RDY to clear (reset)",
        /// `CSTS.SHST` to report shutdown complete (Linux: "shutdown").
        ShutdownComplete => "CSTS.SHST = complete (shutdown)",
        /// An admin command's completion entry.
        AdminCompletion { opcode: u8 } => "completion of admin command {opcode:#04x}",
        /// Deleting the CQ of a pair whose SQ could not be created
        /// (`adapter_delete_cq()`, whose result Linux ignores).
        ReleaseCq { qid: u16 } => "deletion of CQ {qid} after a failed SQ creation",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A queue depth outside `min..=max`.
        QueueDepth { depth: u32, min: u32, max: u32 } => "queue depth {depth} outside {min}..={max}",
        /// Queue id 0 is the admin queue and cannot be an I/O queue.
        QueueId(u16) => "invalid I/O queue id {}",
        /// A page shift outside 12..=27 (`CC.MPS` is 4 bits).
        PageShift(u8) => "page shift {} outside 12..=27",
        /// A transfer of zero bytes.
        EmptyTransfer => "transfer has no bytes",
        /// Too many LBAs for the 16-bit `NLB` field.
        BlockCount(u32) => "block count {} outside 1..=65536",
        /// A DSM range count outside 1..=256.
        RangeCount(u32) => "range count {} outside 1..=256",
        /// Admin commands are legal only in [`State::Ready`].
        NotReady { state: State } => "controller is {state:?}, operation requires Ready",
        /// The operation needs Identify Controller data
        /// ([`identify_controller`](crate::ctrl::Controller::identify_controller)).
        NotIdentified => "controller not identified yet",
        /// Building a PRP list or SGL for a transfer failed.
        Prp(PrpError) => "data pointer construction failed: {}",
        /// A [`PairState`](crate::io::PairState) whose indices no queue of
        /// its depth can be in.
        QueueState => "queue state indices out of range",
        /// Any other argument an `nvme_spec` codec rejected.
        Spec(nvme_spec::Invalid) => "{}",
    }

    /// Controller properties this driver does not support.
    pub enum Unsupported {
        /// The host page size is outside `CAP.MPSMIN..=CAP.MPSMAX`. Linux
        /// fails with "Minimum device page size too large for host"
        /// (`nvme_enable_ctrl`).
        PageSize { host_shift: u8, min_shift: u8, max_shift: u8 }
            => "host page shift {host_shift} outside controller range {min_shift}..={max_shift}",
        /// Identify Controller says the controller cannot do 64-byte SQEs
        /// and 16-byte CQEs (`SQES`/`CQES` ranges exclude 6/4).
        QueueEntrySize { sqes: u8, cqes: u8 }
            => "controller cannot use 64/16-byte queue entries (SQES={sqes:#x}, CQES={cqes:#x})",
        /// `CAP.CSS` offers neither the NVM command set nor the CSI selector.
        CommandSet { css: u8 } => "no usable command set (CAP.CSS={css:#x})",
        /// `CAP.NSSRS` is clear (or VS < 1.1): no NVM Subsystem Reset.
        SubsystemReset => "NVM subsystem reset not supported",
        /// The controller has the `IDENTIFY_CNS` quirk and the requested CNS
        /// is one it mishandles.
        IdentifyCns(u8) => "Identify CNS {:#x} broken on this controller",
        /// SGLs were requested but Identify `SGLS` says they are not supported.
        Sgl => "SGLs not supported by the controller",
        /// `CAP.MQES` is smaller than the admin queue the caller supplied.
        QueueDepth { max: u32 } => "queue depth above controller maximum {max}",
    }

    /// What the controller reported.
    pub enum Fault {
        /// `CSTS.CFS` is set: the controller declared a fatal error and must
        /// be reset. Linux: `nvme_should_reset()`.
        Fatal { csts: u32 } => "controller fatal status (CSTS={csts:#x})",
        /// An admin command completed with a non-success status.
        Command { opcode: u8, status: Status } => "command {opcode:#04x} failed: {status}",
        /// The admin SQ is full: the controller has not reported SQ head
        /// progress for a whole queue of commands.
        AdminQueueFull => "admin submission queue full",
    }
}

impl From<PrpError> for Error {
    #[inline]
    fn from(e: PrpError) -> Self {
        Invalid::Prp(e).into()
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

impl From<nvme_spec::Invalid> for Invalid {
    fn from(e: nvme_spec::Invalid) -> Self {
        match e {
            nvme_spec::Invalid::BufferTooSmall { need, have } => {
                Invalid::BufferTooSmall { need, have }
            }
            nvme_spec::Invalid::EmptyTransfer => Invalid::EmptyTransfer,
            nvme_spec::Invalid::BlockCount(n) => Invalid::BlockCount(n),
            nvme_spec::Invalid::RangeCount(n) => Invalid::RangeCount(n),
            other @ nvme_spec::Invalid::NqnLength(_) => Invalid::Spec(other),
        }
    }
}
