//! Everything that can go wrong, as data.
//!
//! `i801_check_post` turns the host status into an errno; here each
//! outcome is a [`Fault`] carrying what the status said, and
//! [`i2c::BusError::bus_kind`] gives the I2C fault class a client driver sees
//! (through [`i2c::FaultKind`]).

use i2c::{ErrorKind, FaultKind};

hw::errors! {
    /// What a timed-out wait was for. A timed-out transaction has already
    /// been killed (`i801_check_post`: `SMBHSTCNT_KILL`, wait, clear).
    pub enum Wait {
        /// `HOST_BUSY` clear with `INTR` or an error flag (`i801_wait_intr`).
        Transaction => "the transaction to complete (INTR or an error)",
        /// `BYTE_DONE` or an error flag (`i801_wait_byte_done`).
        ByteDone => "BYTE_DONE",
        /// `HOST_BUSY` clear while draining a bad block read (Linux's
        /// unbounded recovery loop, bounded here).
        Drain => "HOST_BUSY to clear after a bad block length",
        /// The host to stop after `SMBHSTCNT_KILL` (the kill sequence's
        /// wait; Linux only logs when it runs out, and so does the driver).
        Kill => "the host to stop after KILL",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A caller-supplied block length outside `1..=32` (`-EINVAL` in the
        /// core, `-EPROTO` in the driver).
        BlockLength(u8) => "block length {} outside 1..=32",
    }
    /// What the controller or driver does not do.
    pub enum Unsupported {
        /// A 10-bit address: the i801 only speaks 7-bit.
        TenBitAddress => "10-bit addresses",
        /// I2C block read without `FEATURE_I2C_BLOCK_READ` ("I2C block read
        /// is unsupported!").
        I2cBlockRead => "I2C block read on this chip",
        /// Block process call without the block buffer (the byte-by-byte
        /// path cannot do it).
        BlockProcCall => "block process call without the block buffer",
        /// `SMBBAR` is unassigned ("SMBus base address uninitialized, upgrade
        /// BIOS").
        NoBaseAddress => "SMBus base address uninitialized (upgrade BIOS)",
    }
    /// What the host status said about a finished transaction, ranked as
    /// `i801_check_post` ranks it.
    pub enum Fault {
        /// `SMBHSTSTS_HOST_BUSY` before starting: firmware or another agent
        /// owns the bus ("SMBus is busy, can't use it!").
        Busy => "SMBus is busy, can't use it",
        /// `SMBHSTSTS_DEV_ERR` without a CRC error: the target did not ACK,
        /// the command was invalid, or the bus timed out ("No response").
        NoResponse => "no response (NAK, invalid command or bus timeout)",
        /// `SMBHSTSTS_DEV_ERR` with `SMBAUXSTS_CRCE`: PEC mismatch.
        Pec => "PEC error",
        /// `SMBHSTSTS_BUS_ERR`: transaction collision ("Lost arbitration";
        /// retried `Retries::arbitration` times before it is returned).
        ArbitrationLost => "lost arbitration",
        /// `SMBHSTSTS_FAILED` on a transaction this driver did not kill: the
        /// host was told to stop (`SMBHSTCNT_KILL`) by another agent, such
        /// as firmware sharing the controller.
        Killed => "transaction killed by another agent (SMBHSTSTS_FAILED)",
        /// The target's SMBus block count was 0 or over 32 ("Illegal SMBus
        /// block read size"). The transaction has been killed.
        BadBlockLength(u8) => "illegal SMBus block read size {}",
    }
}

impl FaultKind for Fault {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Fault::Busy => ErrorKind::Busy,
            Fault::NoResponse => ErrorKind::NoAck,
            Fault::Pec => ErrorKind::Pec,
            Fault::ArbitrationLost => ErrorKind::ArbitrationLost,
            Fault::Killed => ErrorKind::Io,
            Fault::BadBlockLength(_) => ErrorKind::Protocol,
        }
    }
}
