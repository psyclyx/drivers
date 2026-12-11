//! Everything that can go wrong, as data.
//!
//! Linux turns each of these into an errno in `spi-intel.c` (`-EIO` for
//! `FCERR`, `-EACCES` for `AEL`, `-EINVAL`, `-ENODEV`, `-EOPNOTSUPP`, and
//! the MTD layer's `-EROFS` for a write to a read-only partition); here
//! each carries what the hardware or the request said.

use spi_nor::{PlanError, SfdpError};

use crate::wire::DescError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `HSFSTS_CTL.SCIP` to clear (`intel_spi_wait_hw_busy`).
        HwCycle => "the hardware sequencer cycle to finish",
        /// `SSFSTS_CTL.SCIP` to clear (`intel_spi_wait_sw_busy`).
        SwCycle => "the software sequencer cycle to finish",
        /// The flash's `SR_WIP` to clear (`spi_nor_wait_till_ready`).
        FlashReady => "the flash to finish programming or erasing",
    }
    /// Requests the driver refused.
    pub enum Invalid {
        /// A register operation longer than the 64-byte FIFO, or empty
        /// where the cycle needs data.
        Length(usize) => "a register operation of {} bytes (1..=64)",
        /// The opcode is not in the firmware's locked `OPMENU`
        /// (`intel_spi_opcode_index`).
        Opcode(u8) => "opcode {:#04x} is not in the locked opcode menu",
        /// The pending write enable prefix is in neither `PREOP` slot.
        Preop(u8) => "prefix opcode {:#04x} is not programmed",
        /// An atomic prefix pending before an operation that cannot take one.
        AtomicRead => "an atomic prefix pending before a read cycle",
        /// A write or erase into the read-only partition, or past it
        /// (`MTD_WRITEABLE` masked: `-EROFS`).
        WriteProtected { addr: u64 } => "{addr:#x} is write protected",
        /// An access past the end of the flash.
        OutOfRange { addr: u64, len: u64 } => "{len} bytes at {addr:#x} are outside the flash",
        /// No erase type covers the range (`spi_nor_init_erase_cmd_list`).
        Erase(PlanError) => "erase: {}",
        /// The data phase does not match the operation's direction.
        DataPhase => "the data phase does not match the operation",
        /// The flash has not been probed ([`crate::Controller::probe_flash`]).
        NoFlash => "no flash probed",
    }
    /// What the controller or this driver does not do.
    pub enum Unsupported {
        /// The operation is not in the controller's table
        /// (`intel_spi_supports_mem_op`, `-EOPNOTSUPP`).
        Op(u8) => "operation {:#04x} not supported",
        /// The generation has no software sequencer but the firmware's
        /// `LVSCC`/`UVSCC` need one ("software sequencer not supported,
        /// but required").
        SwSequencerRequired => "software sequencer not supported, but required",
        /// The flash descriptor is missing or unusable.
        Descriptor(DescError) => "flash descriptor: {:?}",
        /// The flash's SFDP is unusable.
        Sfdp(SfdpError) => "SFDP: {}",
        /// The flash has no erase type the controller can issue.
        NoEraseType => "no usable erase type",
    }
    /// How the controller said a cycle failed.
    pub enum Fault {
        /// `FCERR`: the cycle was blocked (a protected range, the BIOS
        /// write protection) or malformed (`-EIO`).
        Cycle { addr: u64, status: u32 } => "flash cycle error at {addr:#x} (status {status:#010x})",
        /// `AEL`: the region's access permissions refused it (`-EACCES`).
        Access { addr: u64, status: u32 } => "access error at {addr:#x} (status {status:#010x})",
    }
}
