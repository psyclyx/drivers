//! The SCSI IO request header (`MPI2_SCSI_IO_REQUEST`,
//! `MPI25_SCSI_IO_REQUEST`, `mpi2_init.h`): field offsets and the
//! `Control` and `IoFlags` values. `halos-mpt3sas` fills it for
//! `scsih_qcmd()`; MegaRAID Fusion's `MPI2_RAID_SCSI_IO_REQUEST` is the
//! same header with a RAID context where the SGL would start.

/// Request offsets. MPI 2.0 and 2.5 differ only at 0x10 (`SGLFlags` /
/// `DMAFlags`).
pub mod off {
    /// `DevHandle`.
    pub const DEV_HANDLE: usize = 0x00;
    /// `SenseBufferLowAddress`.
    pub const SENSE_LOW: usize = 0x0c;
    /// `SGLFlags` (MPI 2.0; `DMAFlags` in 2.5).
    pub const SGL_FLAGS: usize = 0x10;
    /// `SenseBufferLength`.
    pub const SENSE_LENGTH: usize = 0x12;
    /// `SGLOffset0`, in dwords.
    pub const SGL_OFFSET0: usize = 0x14;
    /// `DataLength`.
    pub const DATA_LENGTH: usize = 0x1c;
    /// `IoFlags`: the CDB length and flags.
    pub const IO_FLAGS: usize = 0x24;
    /// `LUN[8]`.
    pub const LUN: usize = 0x34;
    /// `Control`.
    pub const CONTROL: usize = 0x3c;
    /// `CDB` (`CDB32`).
    pub const CDB: usize = 0x40;
    /// `SGL`: where a SCSI IO request's scatter/gather list starts.
    pub const SGL: usize = 0x60;
}

/// `MPI2_SCSIIO_CONTROL_*`.
pub mod control {
    /// `MPI2_SCSIIO_CONTROL_NODATATRANSFER`.
    pub const NODATATRANSFER: u32 = 0x0000_0000;
    /// `MPI2_SCSIIO_CONTROL_WRITE`.
    pub const WRITE: u32 = 0x0100_0000;
    /// `MPI2_SCSIIO_CONTROL_READ`.
    pub const READ: u32 = 0x0200_0000;
    /// `MPI2_SCSIIO_CONTROL_DATADIRECTION_MASK`.
    pub const DATADIRECTION_MASK: u32 = 0x0300_0000;
    /// `MPI2_SCSIIO_CONTROL_SIMPLEQ`.
    pub const SIMPLEQ: u32 = 0x0000_0000;
    /// `MPI2_SCSIIO_CONTROL_TLR_ON`.
    pub const TLR_ON: u32 = 0x0000_0040;
}

/// `MPI2_SCSIIO_IOFLAGS_CDBLENGTH_MASK`.
pub const IOFLAGS_CDBLENGTH_MASK: u16 = 0x01ff;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_layout() {
        // The SGL follows the 32-byte CDB; SGLOffset0 counts dwords.
        assert_eq!(off::CDB + 32, off::SGL);
        assert_eq!(off::SGL / 4, 0x18);
        assert_eq!(control::DATADIRECTION_MASK, control::READ | control::WRITE);
    }
}
