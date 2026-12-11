//! What a client driver needs to know about a failed transfer.
//!
//! Every adapter has its own error with the detail its hardware gives
//! (an i801 timeout after the kill sequence, a DesignWare abort source),
//! written as an `hw::errors!` vocabulary. A client driver written against
//! the [`I2c`](crate::I2c)/[`Smbus`](crate::Smbus) traits sees those
//! through [`BusError::bus_kind`], which sorts them into the I2C fault classes
//! of `Documentation/i2c/fault-codes.rst`. An adapter's `hw::Error` is a
//! `BusError` as soon as its `Fault` vocabulary implements [`FaultKind`].
//!
//! There is no errno here: a Linux glue layer maps [`ErrorKind`] to one
//! with the table in this crate's README.

use core::fmt;

use hw::error::{Never, Vocabulary};

/// The class of a bus failure, one per Linux I2C fault code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ErrorKind {
    /// No ACK to the address byte: nothing at that address.
    NoAck,
    /// A data byte was NAKed after the address was ACKed.
    DataNak,
    /// Lost arbitration to another master; retrying may succeed.
    ArbitrationLost,
    /// The transfer did not complete in time.
    Timeout,
    /// SMBus PEC mismatch.
    Pec,
    /// The target broke the protocol, e.g. an SMBus block length of 0 or
    /// over 32.
    Protocol,
    /// Some other I/O failure the hardware reported.
    Io,
    /// The bus is busy (another master, or firmware).
    Busy,
    /// The adapter cannot do this transfer.
    Unsupported,
    /// The request itself is malformed.
    Invalid,
    /// A received block does not fit the caller's buffer.
    Overflow,
    /// The adapter is not answering (registers read all ones).
    Gone,
}

impl ErrorKind {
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

/// An adapter's error type: a plain value (`Copy`, `Eq`, no borrows), so
/// a client driver can carry it in its own error.
pub trait BusError: fmt::Debug + fmt::Display + Copy + Eq + 'static {
    /// What class of failure it is. (Not `kind`: an adapter's `hw::Error`
    /// already has `kind()`, the cross-driver `hw::error::Kind`.)
    fn bus_kind(&self) -> ErrorKind;
}

impl BusError for ErrorKind {
    #[inline]
    fn bus_kind(&self) -> ErrorKind {
        *self
    }
}

/// The I2C fault class of an adapter's device-reported fault (its
/// `errors!` `Fault` enum): what makes the adapter's `hw::Error` a
/// [`BusError`].
pub trait FaultKind {
    /// What class of failure it is. (Not `kind`: an adapter's `hw::Error`
    /// already has `kind()`, the cross-driver `hw::error::Kind`.)
    fn bus_kind(&self) -> ErrorKind;
}

impl FaultKind for Never {
    fn bus_kind(&self) -> ErrorKind {
        match *self {}
    }
}

/// Any adapter error in the shared shape: a timeout, a vanished adapter, a
/// rejected argument or an unsupported request classify the same way for
/// every adapter; a device fault by its own [`FaultKind`].
impl<V: Vocabulary> BusError for hw::Error<V>
where
    V::Fault: FaultKind,
{
    #[inline]
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Self::Timeout { .. } => ErrorKind::Timeout,
            Self::Gone => ErrorKind::Gone,
            Self::Invalid(_) => ErrorKind::Invalid,
            Self::Unsupported(_) => ErrorKind::Unsupported,
            Self::Device(f) => f.bus_kind(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[allow(dead_code, unreachable_pub)]
    mod adapter {
        hw::errors! {
            pub enum Wait { Done => "the transfer to finish" }
            pub enum Invalid { Length(u8) => "length {}" }
            pub enum Fault { Nak => "no ACK" }
        }
        impl crate::FaultKind for Fault {
            fn bus_kind(&self) -> crate::ErrorKind {
                crate::ErrorKind::NoAck
            }
        }
    }

    #[test]
    fn shared_shape_classifies() {
        use adapter::{Error, Fault, Invalid, Wait};
        let t = Error::Timeout {
            waiting_for: Wait::Done,
            timeout: hw::Timeout::new(core::time::Duration::from_millis(1)),
        };
        assert_eq!(BusError::bus_kind(&t), ErrorKind::Timeout);
        assert_eq!(t.kind(), hw::error::Kind::Timeout);
        assert_eq!(BusError::bus_kind(&Error::Gone), ErrorKind::Gone);
        assert_eq!(
            BusError::bus_kind(&Error::from(Invalid::Length(0))),
            ErrorKind::Invalid
        );
        assert_eq!(
            BusError::bus_kind(&Error::from(Fault::Nak)),
            ErrorKind::NoAck
        );
        assert!(ErrorKind::ArbitrationLost.is_retryable() && !ErrorKind::NoAck.is_retryable());
    }
}
