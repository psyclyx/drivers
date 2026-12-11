//! Everything that can go wrong, as data.

use core::fmt;

use pure_hw::Timeout;
use pure_i2c::{BusError, ErrorKind};

use crate::wire::DescError;

/// A failure of an I2C-HID operation. `E` is the adapter's error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The device does not answer its address: the adapter reported
    /// [`ErrorKind::NoAck`] (Linux `-ENXIO`; `i2c_hid_probe_address`
    /// "nothing at this address"). On a bus that is the only way a device
    /// that has gone (powered off, unplugged, hung) shows itself, so every
    /// `NoAck` maps here and the adapter's own error is dropped.
    ControllerGone,
    /// The adapter failed the transfer in any other way.
    Bus(E),
    /// The HID descriptor is unusable (`i2c_hid_fetch_hid_descriptor`
    /// `-ENODEV`, `i2c_hid_parse` `-EINVAL`).
    Descriptor(DescError),
    /// `GET_REPORT` returned another report than the one asked for
    /// ("device returned incorrect report (%d vs %d expected)", `-EINVAL`).
    ReportIdMismatch {
        /// The id asked for.
        want: u8,
        /// The first byte the device returned.
        got: u8,
    },
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device does not offer the operation.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Wait {
    /// The device's interrupt with an input report
    /// ([`I2cHid::poll_input`](crate::I2cHid::poll_input)).
    Input,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Invalid {
    /// The client address is not a valid target address
    /// (`i2c_check_addr_validity`).
    Address,
    /// A buffer is too short for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The report does not fit the 16-bit length field
    /// (`i2c_hid_set_or_send_report`: `data_len > bufsize`, `-EINVAL`).
    ReportTooLong(usize),
    /// The operation needs the HID descriptor, which has not been fetched.
    NoDescriptor,
    /// `GET_REPORT`/`SET_REPORT` of an input report through `SET_REPORT`,
    /// or `GET_REPORT` of an output report (`i2c_hid_get_raw_report`,
    /// `i2c_hid_output_raw_report`: `-EINVAL`).
    ReportType,
}

/// What the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Unsupported {
    /// An output report through the output register on a device whose
    /// `wMaxOutputLength` is 0 (`-ENOSYS`).
    OutputRegister,
}

impl<E> Error<E> {
    /// The adapter's error, with `NoAck` read as the device being gone.
    #[inline]
    pub fn from_bus(e: E) -> Self
    where
        E: BusError,
    {
        if e.kind() == ErrorKind::NoAck {
            Self::ControllerGone
        } else {
            Self::Bus(e)
        }
    }
}

impl<E> From<Invalid> for Error<E> {
    fn from(e: Invalid) -> Self {
        Self::Invalid(e)
    }
}

impl<E> From<Unsupported> for Error<E> {
    fn from(e: Unsupported) -> Self {
        Self::Unsupported(e)
    }
}

impl<E> From<DescError> for Error<E> {
    fn from(e: DescError) -> Self {
        Self::Descriptor(e)
    }
}

impl<E: fmt::Display> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Self::ControllerGone => f.write_str("device not answering its address"),
            Self::Bus(e) => write!(f, "bus: {e}"),
            Self::Descriptor(d) => d.fmt(f),
            Self::ReportIdMismatch { want, got } => {
                write!(
                    f,
                    "device returned incorrect report ({got} vs {want} expected)"
                )
            }
            Self::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Self::Unsupported(u) => write!(f, "unsupported: {u:?}"),
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Input => f.write_str("an input report"),
        }
    }
}

impl<E: fmt::Debug + fmt::Display> core::error::Error for Error<E> {}

impl<E: BusError> BusError for Error<E> {
    fn kind(&self) -> ErrorKind {
        match self {
            Self::Timeout { .. } => ErrorKind::Timeout,
            Self::ControllerGone => ErrorKind::NoAck,
            Self::Bus(e) => e.kind(),
            Self::Descriptor(_) | Self::ReportIdMismatch { .. } => ErrorKind::Protocol,
            Self::Invalid(_) => ErrorKind::Invalid,
            Self::Unsupported(_) => ErrorKind::Unsupported,
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T, E> = core::result::Result<T, Error<E>>;
