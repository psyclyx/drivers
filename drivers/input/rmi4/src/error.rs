//! Everything that can go wrong, as data: `hw::Error` over this crate's
//! vocabulary, whose device faults carry the adapter's error `E`.

use core::fmt;
use core::marker::PhantomData;

use i2c::{BusError, ErrorKind, FaultKind, SmbusError};

// `errors!` writes the label tables; the vocabulary is generic over the
// adapter's error, so `Vocab<E>` and `Error<E>` below are written out and
// the macro's own (non-generic) `Vocab`/`Error`/`Result` stay unused here.
#[allow(dead_code, unreachable_pub)]
mod table {
    hw::errors! {
        /// What a result that Linux ignores was for. Nothing here times out.
        pub enum Wait {
            /// The PDT properties register (`rmi_driver_probe` carries on
            /// without it).
            PdtProperties => "the PDT properties",
            /// The pending input of the pass-through port
            /// (`rmi_f03_pt_open` drops it, also if the read fails).
            PassDrain => "the pending pass-through input",
        }
        /// Arguments the driver rejected.
        pub enum Invalid {
            /// The client address is not a valid target address.
            Address => "not a valid target address",
            /// The operation needs [`Rmi4::start`](crate::Rmi4::start) first.
            NotStarted => "the pad has not been started",
        }
        /// What the device or the adapter does not offer.
        pub enum Unsupported {
            /// The adapter has no SMBus block reads or no Host Notify
            /// (`rmi_smb_probe`).
            Adapter => "the adapter lacks SMBus block reads or Host Notify",
            /// An SMBus protocol version other than 2 and 3.
            Version(u8) => "SMBus protocol version {}",
            /// More functions than [`MAX_FUNCTIONS`](crate::wire::pdt::MAX_FUNCTIONS).
            Functions => "too many functions",
            /// More interrupt sources than a mask has bits.
            Interrupts(u8) => "{} interrupt sources",
            /// F12 without register descriptors, or with more in front of
            /// its contacts than the driver reads.
            Descriptors => "the layout of F12",
            /// There is no F03.
            PassThrough => "no pass-through port",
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
    /// Page 0 has no F01, without which nothing works (`rmi_initial_reset`).
    NoDeviceControl,
    /// The pad restarted while it was being configured; its status.
    Restarted(u8),
    /// A register descriptor contradicts itself.
    Descriptor,
}

impl<E: fmt::Display> fmt::Display for Fault<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bus(e) => write!(f, "bus: {e}"),
            Self::NoDeviceControl => f.write_str("no device control function"),
            Self::Restarted(s) => write!(f, "restarted while being configured (status {s:#04x})"),
            Self::Descriptor => f.write_str("malformed register descriptor"),
        }
    }
}

impl<E: BusError> FaultKind for Fault<E> {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Self::Bus(e) => e.bus_kind(),
            _ => ErrorKind::Protocol,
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

/// A failure of an RMI4 operation over an adapter whose error is `E`. A
/// pad that does not answer its address is `Gone`.
pub type Error<E> = hw::Error<Vocab<SmbusError<E>>>;

/// `Result` with this crate's error.
pub type Result<T, E> = core::result::Result<T, Error<E>>;

impl<E: BusError> From<Invalid> for hw::Error<Vocab<E>> {
    #[inline]
    fn from(v: Invalid) -> Self {
        Self::Invalid(v)
    }
}

impl<E: BusError> From<Unsupported> for hw::Error<Vocab<E>> {
    #[inline]
    fn from(v: Unsupported) -> Self {
        Self::Unsupported(v)
    }
}

/// The adapter's error, with an address NAK or an adapter that is gone
/// itself read as the device being gone.
#[inline]
pub fn from_bus<E: BusError>(e: E) -> hw::Error<Vocab<E>> {
    if matches!(e.bus_kind(), ErrorKind::NoAck | ErrorKind::Gone) {
        hw::Error::Gone
    } else {
        hw::Error::Device(Fault::Bus(e))
    }
}
