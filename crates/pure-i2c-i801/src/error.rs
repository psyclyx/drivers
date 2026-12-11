//! Everything that can go wrong, as data.
//!
//! `i801_check_post` turns the host status into an errno; here each
//! outcome is a variant with the status that caused it, and
//! [`pure_i2c::BusError::kind`] gives the errno class a client driver
//! sees.

use core::fmt;

use pure_hw::Timeout;
use pure_i2c::{BusError, ErrorKind};

/// A failed SMBus transaction or probe step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed. For a transaction, the kill sequence has
    /// already run (`i801_check_post`: `SMBHSTCNT_KILL`, wait, clear).
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The status register reads all ones: the controller is gone.
    ControllerGone,
    /// `SMBHSTSTS_HOST_BUSY` before starting: firmware or another agent
    /// owns the bus ("SMBus is busy, can't use it!", `-EBUSY`).
    Busy,
    /// `SMBHSTSTS_DEV_ERR` without a CRC error: the target did not ACK,
    /// the command was invalid, or the bus timed out ("No response",
    /// `-ENXIO`).
    NoResponse,
    /// `SMBHSTSTS_DEV_ERR` with `SMBAUXSTS_CRCE`: PEC mismatch (`-EBADMSG`).
    Pec,
    /// `SMBHSTSTS_BUS_ERR`: transaction collision ("Lost arbitration",
    /// `-EAGAIN`; retried `Config::retries` times before it is returned).
    ArbitrationLost,
    /// `SMBHSTSTS_FAILED`: the controller killed the transaction
    /// ("Transaction failed", `-EIO`).
    Failed,
    /// The target's SMBus block count was 0 or over 32 ("Illegal SMBus
    /// block read size", `-EPROTO`).
    BadBlockLength(u8),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The controller or this driver cannot do it.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `HOST_BUSY` clear with `INTR` or an error flag (`i801_wait_intr`).
    Transaction,
    /// `BYTE_DONE` or an error flag (`i801_wait_byte_done`).
    ByteDone,
    /// `HOST_BUSY` clear while draining a bad block read (Linux's
    /// unbounded recovery loop, bounded here).
    Drain,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A caller-supplied block length outside `1..=32` (`-EINVAL` in the
    /// core, `-EPROTO` in the driver).
    BlockLength(u8),
}

/// What the controller or driver does not do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// A 10-bit address: the i801 only speaks 7-bit.
    TenBitAddress,
    /// I2C block read without `FEATURE_I2C_BLOCK_READ` ("I2C block read
    /// is unsupported!").
    I2cBlockRead,
    /// Block process call without the block buffer (`-EOPNOTSUPP` from the
    /// byte-by-byte path).
    BlockProcCall,
    /// The PCI function is not one `i2c-i801` binds.
    Device,
    /// `SMBBAR` is unassigned ("SMBus base address uninitialized, upgrade
    /// BIOS").
    NoBaseAddress,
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

impl BusError for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::Timeout { .. } => ErrorKind::Timeout,
            Error::ControllerGone => ErrorKind::Gone,
            Error::Busy => ErrorKind::Busy,
            Error::NoResponse => ErrorKind::NoAck,
            Error::Pec => ErrorKind::Pec,
            Error::ArbitrationLost => ErrorKind::ArbitrationLost,
            Error::Failed => ErrorKind::Io,
            Error::BadBlockLength(_) => ErrorKind::Protocol,
            Error::Invalid(_) => ErrorKind::Invalid,
            Error::Unsupported(_) => ErrorKind::Unsupported,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("SMBus controller not responding (status reads all ones)")
            }
            Error::Busy => f.write_str("SMBus is busy, can't use it"),
            Error::NoResponse => f.write_str("no response (NAK, invalid command or bus timeout)"),
            Error::Pec => f.write_str("PEC error"),
            Error::ArbitrationLost => f.write_str("lost arbitration"),
            Error::Failed => f.write_str("transaction failed (killed)"),
            Error::BadBlockLength(n) => write!(f, "illegal SMBus block read size {n}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u:?}"),
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Wait::Transaction => "the transaction to complete (INTR or an error)",
            Wait::ByteDone => "BYTE_DONE",
            Wait::Drain => "HOST_BUSY to clear after a bad block length",
        })
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
