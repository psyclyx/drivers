//! Everything that can go wrong, as data: `hw::Error` over this crate's
//! vocabulary, whose device faults carry the adapter's error `E`.

use core::fmt;
use core::marker::PhantomData;

use i2c::{BusError, ErrorKind, FaultKind};

use crate::wire::DescError;

// `errors!` writes the label tables; the vocabulary is generic over the
// adapter's error, so `Vocab<E>` and `Error<E>` below are written out and
// the macro's own (non-generic) `Vocab`/`Error`/`Result` stay unused here.
#[allow(dead_code, unreachable_pub)]
mod table {
    hw::errors! {
        /// What a timed-out wait was for.
        pub enum Wait {
            /// The device's interrupt with an input report
            /// ([`I2cHid::poll_input`](crate::I2cHid::poll_input)).
            Input => "an input report",
            /// The zero-length input report that acknowledges a reset
            /// (`i2c_hid_finish_hwreset`; a timeout is only warned about,
            /// as Linux does, so this label appears in events, not errors).
            ResetAck => "the reset acknowledgement",
            /// A command whose failure Linux ignores (the `SET_POWER SLEEP`
            /// after a failed `RESET`); appears in `Event::Ignored`.
            PowerSleep => "SET_POWER SLEEP",
        }
        /// Arguments the driver rejected.
        pub enum Invalid {
            /// The client address is not a valid target address
            /// (`i2c_check_addr_validity`).
            Address => "not a valid target address",
            /// A buffer is too short for its purpose.
            BufferTooSmall { need: usize, have: usize } => "buffer too small ({have} bytes, need {need})",
            /// The report does not fit the 16-bit length field
            /// (`i2c_hid_set_or_send_report`: `data_len > bufsize`).
            ReportTooLong(usize) => "report of {} bytes does not fit the length field",
            /// The operation needs the HID descriptor, which has not been fetched.
            NoDescriptor => "no HID descriptor yet",
            /// `GET_REPORT`/`SET_REPORT` of an input report through `SET_REPORT`,
            /// or `GET_REPORT` of an output report (`i2c_hid_get_raw_report`,
            /// `i2c_hid_output_raw_report`).
            ReportType => "report type not allowed for this request",
        }
        /// What the device does not offer.
        pub enum Unsupported {
            /// An output report through the output register on a device whose
            /// `wMaxOutputLength` is 0.
            OutputRegister => "output register (wMaxOutputLength is 0)",
        }
    }
}

pub use table::{Invalid, Unsupported, Wait};

/// What the device or the bus under it reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault<E> {
    /// The adapter failed the transfer (any way but a NAK of the address:
    /// that is [`hw::Error::Gone`]).
    Bus(E),
    /// The HID descriptor is unusable (`i2c_hid_fetch_hid_descriptor`
    /// `-ENODEV`, `i2c_hid_parse` `-EINVAL`).
    Descriptor(DescError),
    /// `GET_REPORT` returned another report than the one asked for
    /// ("device returned incorrect report (%d vs %d expected)").
    ReportIdMismatch {
        /// The id asked for.
        want: u8,
        /// The first byte the device returned.
        got: u8,
    },
}

impl<E: fmt::Display> fmt::Display for Fault<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bus(e) => write!(f, "bus: {e}"),
            Self::Descriptor(d) => d.fmt(f),
            Self::ReportIdMismatch { want, got } => write!(
                f,
                "device returned incorrect report ({got} vs {want} expected)"
            ),
        }
    }
}

impl<E: BusError> FaultKind for Fault<E> {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Self::Bus(e) => e.bus_kind(),
            Self::Descriptor(_) | Self::ReportIdMismatch { .. } => ErrorKind::Protocol,
        }
    }
}

/// This crate's error vocabulary over the adapter's error `E`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vocab<E>(PhantomData<E>);

impl<E: BusError> hw::error::Vocabulary for Vocab<E> {
    type Wait = Wait;
    type Invalid = Invalid;
    type Unsupported = Unsupported;
    type Fault = Fault<E>;
}

/// A failure of an I2C-HID operation over an adapter whose error is `E`.
/// The device not answering its address (a NAK, Linux `-ENXIO`,
/// `i2c_hid_probe_address`'s "nothing at this address") is `Gone`: on a
/// bus that is the only way a device that has gone (powered off,
/// unplugged, hung) shows itself.
pub type Error<E> = hw::Error<Vocab<E>>;

/// `Result` with this crate's error.
pub type Result<T, E> = core::result::Result<T, Error<E>>;

impl<E: BusError> From<Invalid> for Error<E> {
    #[inline]
    fn from(v: Invalid) -> Self {
        Self::Invalid(v)
    }
}

impl<E: BusError> From<Unsupported> for Error<E> {
    #[inline]
    fn from(v: Unsupported) -> Self {
        Self::Unsupported(v)
    }
}

impl<E: BusError> From<DescError> for Error<E> {
    #[inline]
    fn from(d: DescError) -> Self {
        Self::Device(Fault::Descriptor(d))
    }
}

/// The adapter's error, with an address NAK read as the device being
/// gone, and an adapter that is gone itself (its registers read all ones,
/// `ErrorKind::Gone`) as `Gone` too: nothing below the client answers.
/// (Linux has nothing to fold: `i2c_dw_xfer()` returns what its wait
/// produced and `i2c_hid_xfer()` passes it up as an errno.)
#[inline]
pub fn from_bus<E: BusError>(e: E) -> Error<E> {
    if matches!(e.bus_kind(), ErrorKind::NoAck | ErrorKind::Gone) {
        Error::Gone
    } else {
        Error::Device(Fault::Bus(e))
    }
}
