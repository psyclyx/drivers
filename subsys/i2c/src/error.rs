//! What a client driver needs to know about a failed transfer.
//!
//! Every adapter has its own error enum with the detail its hardware gives
//! (an i801 `Timeout { waiting_for, .. }` after the kill sequence, a
//! DesignWare abort source). A client driver written against the
//! [`I2c`](crate::I2c)/[`Smbus`](crate::Smbus) traits sees those through
//! [`BusError::kind`], which classifies them the way Linux's errno values
//! do (`Documentation/i2c/fault-codes.rst`).

use core::fmt;

/// The class of a bus failure, one per Linux I2C fault code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ErrorKind {
    /// No ACK to the address byte: nothing at that address (`-ENXIO`).
    NoAck,
    /// A data byte was NAKed after the address was ACKed (`-EIO`, Linux
    /// cannot tell this apart from other I/O errors on most adapters).
    DataNak,
    /// Lost arbitration to another master; retrying may succeed (`-EAGAIN`).
    ArbitrationLost,
    /// The transfer did not complete in time (`-ETIMEDOUT`).
    Timeout,
    /// SMBus PEC mismatch (`-EBADMSG`).
    Pec,
    /// The target broke the protocol, e.g. an SMBus block length of 0 or
    /// over 32 (`-EPROTO`).
    Protocol,
    /// Some other I/O failure the hardware reported (`-EIO`).
    Io,
    /// The bus is busy (another master, or firmware) (`-EBUSY`).
    Busy,
    /// The adapter cannot do this transfer (`-EOPNOTSUPP`).
    Unsupported,
    /// The request itself is malformed (`-EINVAL`).
    Invalid,
    /// A received block does not fit the caller's buffer (`-EMSGSIZE`).
    Overflow,
    /// The adapter is not answering (registers read all ones) (`-ENODEV`).
    Gone,
}

impl ErrorKind {
    /// The Linux errno (negative), for logs and for a kernel glue layer
    /// that must hand one up.
    #[must_use]
    pub const fn errno(self) -> i32 {
        match self {
            Self::NoAck => -6,              // ENXIO
            Self::DataNak | Self::Io => -5, // EIO
            Self::ArbitrationLost => -11,   // EAGAIN
            Self::Timeout => -110,          // ETIMEDOUT
            Self::Pec => -74,               // EBADMSG
            Self::Protocol => -71,          // EPROTO
            Self::Busy => -16,              // EBUSY
            Self::Unsupported => -95,       // EOPNOTSUPP
            Self::Invalid => -22,           // EINVAL
            Self::Overflow => -90,          // EMSGSIZE
            Self::Gone => -19,              // ENODEV
        }
    }

    /// Is it worth retrying the same transfer (Linux retries `-EAGAIN`
    /// `adapter->retries` times)?
    #[must_use]
    pub const fn is_retryable(self) -> bool {
        matches!(self, Self::ArbitrationLost)
    }
}

impl fmt::Display for ErrorKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoAck => "no ACK (nothing at that address)",
            Self::DataNak => "data byte NAKed",
            Self::ArbitrationLost => "arbitration lost",
            Self::Timeout => "timed out",
            Self::Pec => "PEC mismatch",
            Self::Protocol => "protocol violation",
            Self::Io => "I/O error",
            Self::Busy => "bus busy",
            Self::Unsupported => "not supported by the adapter",
            Self::Invalid => "invalid request",
            Self::Overflow => "block larger than the buffer",
            Self::Gone => "adapter not responding",
        })
    }
}

impl core::error::Error for ErrorKind {}

/// An adapter's error type.
pub trait BusError: fmt::Debug + fmt::Display {
    /// What class of failure it is.
    fn kind(&self) -> ErrorKind;
}

impl BusError for ErrorKind {
    #[inline]
    fn kind(&self) -> ErrorKind {
        *self
    }
}
