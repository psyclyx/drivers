//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned
//! so the caller can decide between retrying, resetting the port or the
//! HBA, and giving up; Linux takes those decisions in `libata-eh.c`
//! (`ata_eh_link_autopsy()`, `ata_eh_reset()`), and the pure policy
//! equivalents live in [`crate::ctrl`].

use pure_hw::{Timeout, WaitError};

use crate::regs::{PortIrq, SError};
use crate::wire::cmd::PrdtError;
use crate::wire::taskfile::{AtaError, DeviceClass, Status};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: the HBA is no longer answering on the
    /// bus (`ahci_stop_engine()`: "AHCI controller unavailable!"; also
    /// reported by every register wait).
    ControllerGone,
    /// `GHC.AE` would not stay set after five attempts
    /// (`ahci_enable_ahci()`: `WARN_ON(1)`).
    AhciEnableFailed {
        /// The last `GHC` value.
        ghc: u32,
    },
    /// The BIOS kept the handoff semaphore (AHCI 1.3.1 §10.6.3).
    HandoffFailed {
        /// The last `BOHC` value.
        bohc: u32,
    },
    /// The link did not come online after COMRESET: `SStatus.DET != 3`
    /// (`sata_link_hardreset()`: "if link is offline nothing more to do").
    LinkOffline {
        /// `SStatus` as last read.
        sstatus: u32,
    },
    /// `SStatus.DET` never stabilised within the debounce window
    /// (`sata_link_debounce()` returns `-EPIPE`: "tell upper layer to lower
    /// link speed").
    LinkUnstable,
    /// `PxTFD.STS` stayed `0xff` past the `0xff` wait: no device drove the
    /// bus (`ata_wait_ready()` returns `-ENODEV`).
    NoDevice,
    /// The device class is one this driver does not drive.
    Unsupported(Unsupported),
    /// The device completed a command with `ERR` or `DF` set
    /// (`AC_ERR_DEV`).
    Command {
        /// The command's opcode.
        opcode: u8,
        /// Status register.
        status: Status,
        /// Error register.
        error: AtaError,
    },
    /// The port reported an error while a control-path command was
    /// outstanding; a reset is required (`ahci_error_intr()`).
    PortError {
        /// `PxIS` at the time.
        irq: PortIrq,
        /// `PxSERR` at the time (cleared by the driver).
        serror: SError,
        /// `PxTFD` at the time.
        tfd: u32,
    },
    /// IDENTIFY DEVICE data is not for an ATA device (`ata_dev_read_id()`:
    /// "device reports invalid type").
    InvalidIdentify,
    /// The NCQ error log did not name a queued command (byte 0 bit 7 set;
    /// Linux `-ENOENT`) or named a tag that was not active ("log page 10h
    /// reported inactive tag").
    NcqLogUnusable {
        /// The tag the page named, if any.
        tag: Option<u8>,
    },
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// Building a PRDT failed.
    Prdt(PrdtError),
    /// A data-path issue failed.
    Issue(IssueError),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `GHC.HR` to self-clear (`ahci_reset_controller()`, 1 s).
    HbaReset,
    /// `BOHC.BOS` to clear after setting `OOS` (AHCI §10.6.3).
    BiosHandoff,
    /// `PxCMD.CR` to clear after clearing `ST` (`ahci_stop_engine()`, 500 ms).
    EngineStop,
    /// `PxCMD.FR` to clear after clearing `FRE` (`ahci_stop_fis_rx()`, 1 s).
    FisRxStop,
    /// `PxCMD.CLO` to clear (`ahci_kick_engine()`, 500 ms).
    CommandListOverride,
    /// `PxCI` bit 0 to clear for the first software reset FIS
    /// (`ahci_exec_polled_cmd()`).
    SoftresetFis,
    /// `PxTFD.STS.BSY` to clear after a reset (`ata_wait_ready()`).
    DeviceReady,
    /// A control-path command to complete (`ata_exec_internal()`).
    Command {
        /// Its opcode.
        opcode: u8,
    },
}

/// Device classes this driver does not drive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// A port multiplier answered the reset (`ATA_DEV_PMP`). FIS-based
    /// and command-based switching are not implemented.
    PortMultiplier,
    /// Any other class the ATA disk path cannot configure.
    Class(DeviceClass),
    /// The device has no LBA addressing (CHS only, `ata_dev_config_chs()`).
    ChsOnly,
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
    /// A buffer is above 4 GiB on an HBA without `CAP.S64A`.
    Address64,
    /// A sector range outside LBA48 (or LBA28 for a 28-bit device).
    Range {
        /// First sector.
        block: u64,
        /// Sector count.
        n_block: u32,
    },
    /// The range needs LBA48 and the device has none.
    NoLba48,
    /// FUA was requested on a read.
    FuaRead,
    /// A transfer of zero bytes/sectors.
    EmptyTransfer,
    /// Port number not in `PI`, or beyond `CAP.NP`.
    PortNotImplemented(u8),
    /// Slot number at or beyond the HBA's `CAP.NCS + 1`.
    SlotOutOfRange(u8),
    /// A control-path operation needs an idle port but commands are in
    /// flight.
    PortBusy {
        /// `PxCI | PxSACT` bits the driver has issued.
        in_flight: u32,
    },
    /// The requested command slot count is not in `1..=32`.
    SlotCount(u32),
}

/// Why [`crate::port::Port::issue`] refused a command. Small and `Copy`;
/// the data path never formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IssueError {
    /// Slot is at or beyond the port's slot count.
    SlotOutOfRange,
    /// Slot has a command in flight.
    SlotBusy,
    /// Slot was not obtained from `reserve`.
    NotReserved,
    /// Mixing an NCQ command with non-NCQ commands in flight (or vice
    /// versa); Linux `ata_std_qc_defer()` defers instead.
    ProtocolMix,
    /// More segments than the command table has PRDT entries.
    TooManySegments,
    /// A segment violates the PRDT rules.
    Prdt(PrdtError),
    /// The port's command engine is not started (`PxCMD.ST` clear as far as
    /// the driver knows).
    NotRunning,
}

impl From<PrdtError> for Error {
    fn from(e: PrdtError) -> Self {
        Error::Prdt(e)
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

impl From<IssueError> for Error {
    fn from(e: IssueError) -> Self {
        Error::Issue(e)
    }
}

impl From<PrdtError> for IssueError {
    fn from(e: PrdtError) -> Self {
        IssueError::Prdt(e)
    }
}

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Error::ControllerGone,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => f.write_str("HBA not responding (registers read all ones)"),
            Error::AhciEnableFailed { ghc } => {
                write!(f, "GHC.AE would not set (GHC={ghc:#x})")
            }
            Error::HandoffFailed { bohc } => {
                write!(f, "BIOS kept the handoff semaphore (BOHC={bohc:#x})")
            }
            Error::LinkOffline { sstatus } => {
                write!(f, "link offline after reset (SStatus={sstatus:#x})")
            }
            Error::LinkUnstable => f.write_str("link did not debounce"),
            Error::NoDevice => f.write_str("no device (status stayed 0xff)"),
            Error::Unsupported(u) => write!(f, "unsupported device: {u:?}"),
            Error::Command {
                opcode,
                status,
                error,
            } => write!(
                f,
                "command {opcode:#04x} failed: status {:#04x} error {:#04x}",
                status.0, error.0
            ),
            Error::PortError { irq, serror, tfd } => write!(
                f,
                "port error: PxIS={:#x} PxSERR={:#x} PxTFD={tfd:#x}",
                irq.raw(),
                serror.raw()
            ),
            Error::InvalidIdentify => f.write_str("IDENTIFY data is not for an ATA device"),
            Error::NcqLogUnusable { tag } => {
                write!(f, "NCQ error log unusable (tag {tag:?})")
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Prdt(p) => write!(f, "PRDT construction failed: {p:?}"),
            Error::Issue(i) => write!(f, "command issue failed: {i:?}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::HbaReset => f.write_str("GHC.HR to clear (HBA reset)"),
            Wait::BiosHandoff => f.write_str("BOHC.BOS to clear (BIOS/OS handoff)"),
            Wait::EngineStop => f.write_str("PxCMD.CR to clear (engine stop)"),
            Wait::FisRxStop => f.write_str("PxCMD.FR to clear (FIS receive stop)"),
            Wait::CommandListOverride => f.write_str("PxCMD.CLO to clear"),
            Wait::SoftresetFis => f.write_str("the SRST FIS to be accepted (PxCI bit 0)"),
            Wait::DeviceReady => f.write_str("PxTFD.STS.BSY to clear (device ready)"),
            Wait::Command { opcode } => write!(f, "completion of command {opcode:#04x}"),
        }
    }
}
