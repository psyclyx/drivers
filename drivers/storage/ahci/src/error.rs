//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned
//! so the caller can decide between retrying, resetting the port or the
//! HBA, and giving up; Linux takes those decisions in `libata-eh.c`
//! (`ata_eh_link_autopsy()`, `ata_eh_reset()`), and the pure policy
//! equivalents live in [`crate::ctrl`].
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: a timed-out wait
//! ([`Wait`]), the HBA gone from the bus (`Error::Gone`, a register read all
//! ones: `ahci_stop_engine()`'s "AHCI controller unavailable!"), a rejected
//! argument ([`Invalid`]), a device class the driver does not drive
//! ([`Unsupported`]), and what the HBA or device reported ([`Fault`]).

use crate::regs::{PortIrq, SError};
use crate::wire::cmd::PrdtError;
use crate::wire::taskfile::{AtaError, DeviceClass, Status};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `GHC.HR` to self-clear (`ahci_reset_controller()`, 1 s).
        HbaReset => "GHC.HR to clear (HBA reset)",
        /// `BOHC.BOS` to clear within the initial 25 ms after setting `OOS`
        /// (AHCI §10.6.3); a timeout here is not an error if the BIOS set
        /// `BB`.
        BiosRelease => "BOHC.BOS to clear (BIOS/OS handoff, initial window)",
        /// `BOHC.BOS` to clear within the 2 s busy window (AHCI §10.6.3).
        BiosHandoff => "BOHC.BOS to clear (BIOS/OS handoff, BIOS busy)",
        /// `PxCMD.CR` to clear after clearing `ST` (`ahci_stop_engine()`, 500 ms).
        EngineStop => "PxCMD.CR to clear (engine stop)",
        /// `PxCMD.FR` to clear after clearing `FRE` (`ahci_stop_fis_rx()`, 1 s).
        FisRxStop => "PxCMD.FR to clear (FIS receive stop)",
        /// `PxCMD.CLO` to clear (`ahci_kick_engine()`, 500 ms).
        CommandListOverride => "PxCMD.CLO to clear",
        /// `PxCI` bit 0 to clear for the first software reset FIS
        /// (`ahci_exec_polled_cmd()`).
        SoftresetFis => "the SRST FIS to be accepted (PxCI bit 0)",
        /// `PxTFD.STS.BSY` to clear after a reset (`ata_wait_ready()`).
        DeviceReady => "PxTFD.STS.BSY to clear (device ready)",
        /// A control-path command to complete (`ata_exec_internal()`).
        Command { opcode: u8 } => "completion of command {opcode:#04x}",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A buffer is above 4 GiB on an HBA without `CAP.S64A`.
        Address64 => "buffer above 4 GiB on a 32-bit HBA",
        /// A sector range outside LBA48 (or LBA28 for a 28-bit device).
        Range { block: u64, n_block: u32 } => "sectors {block}+{n_block} out of range",
        /// The range needs LBA48 and the device has none.
        NoLba48 => "range needs LBA48",
        /// FUA was requested on a read.
        FuaRead => "FUA on a read",
        /// A transfer of zero bytes/sectors.
        EmptyTransfer => "empty transfer",
        /// `exec_internal` was given no timeouts, so no attempt.
        NoTimeouts => "no command timeouts given",
        /// Port number not in `PI`, or beyond `CAP.NP`.
        PortNotImplemented(u8) => "port {} not implemented",
        /// Slot number at or beyond the HBA's `CAP.NCS + 1`.
        SlotOutOfRange(u8) => "slot {} out of range",
        /// A control-path operation needs an idle port but commands are in
        /// flight (`PxCI | PxSACT` bits the driver has issued).
        PortBusy { in_flight: u32 } => "port busy (in flight {in_flight:#x})",
        /// The requested command slot count is not in `1..=32`.
        SlotCount(u32) => "{} command slots",
        /// Building a PRDT failed.
        Prdt(PrdtError) => "PRDT construction failed: {:?}",
        /// A data-path issue failed.
        Issue(IssueError) => "command issue failed: {:?}",
    }

    /// Device classes this driver does not drive.
    pub enum Unsupported {
        /// A port multiplier answered the reset (`ATA_DEV_PMP`). FIS-based
        /// and command-based switching are not implemented.
        PortMultiplier => "port multiplier",
        /// Any other class the ATA disk path cannot configure.
        Class(DeviceClass) => "device class {:?}",
        /// The device has no LBA addressing (CHS only, `ata_dev_config_chs()`).
        ChsOnly => "CHS-only device",
    }

    /// What the HBA or the device reported.
    pub enum Fault {
        /// `GHC.AE` would not stay set after `Retries::ahci_enable` attempts
        /// (`ahci_enable_ahci()`: `WARN_ON(1)`).
        AhciEnable { ghc: u32 } => "GHC.AE would not set (GHC {ghc:#x})",
        /// The BIOS kept the handoff semaphore without setting `BB` (AHCI
        /// 1.3.1 §10.6.3).
        Handoff { bohc: u32 } => "BIOS kept the handoff semaphore (BOHC {bohc:#x})",
        /// The link did not come online after COMRESET: `SStatus.DET != 3`
        /// (`sata_link_hardreset()`: "if link is offline nothing more to do").
        LinkOffline { sstatus: u32 } => "link offline after reset (SStatus {sstatus:#x})",
        /// `SStatus.DET` never stabilised within the debounce window
        /// (`sata_link_debounce()` returns `-EPIPE`: "tell upper layer to
        /// lower link speed").
        LinkUnstable => "link did not debounce",
        /// `PxTFD.STS` stayed `0xff` with the link offline: no device drove
        /// the bus (`ata_wait_ready()` returns `-ENODEV`).
        NoDevice => "no device (status 0xff)",
        /// The device completed a command with `ERR` or `DF` set
        /// (`AC_ERR_DEV`).
        Command { opcode: u8, status: Status, error: AtaError } =>
            "command {opcode:#04x} failed: {status:?} {error:?}",
        /// The port reported an error while a control-path command was
        /// outstanding; a reset is required (`ahci_error_intr()`). `PxIS`,
        /// `PxSERR` (cleared by the driver) and `PxTFD` at the time.
        PortError { irq: PortIrq, serror: SError, tfd: u32 } =>
            "port error: {irq:?} {serror:?} PxTFD {tfd:#x}",
        /// IDENTIFY DEVICE data is not for an ATA device (`ata_dev_read_id()`:
        /// "device reports invalid type").
        InvalidIdentify => "IDENTIFY data is not for an ATA device",
        /// The NCQ error log did not name a queued command (byte 0 bit 7
        /// set; Linux `-ENOENT`) or named a tag that was not active ("log
        /// page 10h reported inactive tag").
        NcqLogUnusable { tag: Option<u8> } => "NCQ error log unusable (tag {tag:?})",
    }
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
    #[inline]
    fn from(e: PrdtError) -> Self {
        Invalid::Prdt(e).into()
    }
}

impl From<IssueError> for Error {
    #[inline]
    fn from(e: IssueError) -> Self {
        Invalid::Issue(e).into()
    }
}

impl From<PrdtError> for IssueError {
    #[inline]
    fn from(e: PrdtError) -> Self {
        IssueError::Prdt(e)
    }
}
