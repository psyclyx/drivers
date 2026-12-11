//! Errors the driver reports to its caller: the shared [`hw::Error`]
//! shape with this crate's vocabulary.
//!
//! | Kind | Here |
//! |------|------|
//! | `Timeout { waiting_for, .. }` | a class request or host operation ran out of time ([`Wait`] names it) |
//! | `Gone` | the host controller is gone |
//! | `Invalid(_)` | the caller passed something the driver cannot use ([`Invalid`]) |
//! | `Unsupported(_)` | a function or host feature this crate does not drive ([`Unsupported`]) |
//! | `Device(_)` | the function misbehaved or cannot be bound ([`Fault`]): it left, a transfer failed, its descriptors are unusable |
//!
//! [`ErrorExt`] asks the two questions the bind sequence asks of an
//! error (gone? stalled?).

use core::fmt;

use usb::host::TransferError;

hw::errors! {
    /// What a wait or a failing transfer was for.
    pub enum Wait {
        /// SET_INTERFACE on the data interface.
        SetInterface => "SET_INTERFACE on the data interface",
        /// GET_NTB_PARAMETERS.
        NtbParameters => "GET_NTB_PARAMETERS",
        /// SET_CRC_MODE.
        CrcMode => "SET_CRC_MODE",
        /// SET_NTB_FORMAT.
        NtbFormat => "SET_NTB_FORMAT",
        /// SET_NTB_INPUT_SIZE.
        NtbInputSize => "SET_NTB_INPUT_SIZE",
        /// GET/SET_MAX_DATAGRAM_SIZE.
        MaxDatagramSize => "GET/SET_MAX_DATAGRAM_SIZE",
        /// The `iMACAddress` string.
        MacAddress => "the MAC address string",
        /// SET_ETHERNET_PACKET_FILTER.
        PacketFilter => "SET_ETHERNET_PACKET_FILTER",
        /// CLEAR_FEATURE(ENDPOINT_HALT) on a data or status endpoint.
        ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
        /// The host-side reset of an endpoint after a bus error.
        ResetEndpoint => "the host to reset the endpoint",
        /// Cancelling queued transfers.
        Cancel => "transfers to be cancelled",
        /// Queueing a bulk or interrupt transfer.
        Submit => "a transfer to be queued",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as required.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// Negotiated parameters that break an invariant of the data path
        /// (built by hand rather than by [`Ncm::bind`](crate::Ncm::bind)).
        Params => "negotiated parameters break a data-path invariant",
        /// An MTU above the negotiated `max_mtu` (the net core's check).
        Mtu(u32) => "MTU {} above the function's maximum",
    }
    /// What this crate does not drive.
    pub enum Unsupported {
        /// An MBIM function (`cdc_mbim.c`'s business).
        Mbim => "MBIM functions",
        /// The host controller cannot do what was asked (a transfer kind,
        /// a per-transfer cancel).
        Host => "the host controller cannot do this",
    }
    /// What the function or the bus did wrong.
    pub enum Fault {
        /// The device left the bus.
        Disconnected => "device disconnected",
        /// A transfer failed (stall, babble, transaction error) during `during`.
        Transfer { error: TransferError, during: Wait } => "{error} during {during}",
        /// The function cannot be bound (`cdc_ncm_bind_common` returns
        /// `-ENODEV`).
        Bind(Bind) => "bind failed: {}",
        /// Any other USB core error (a malformed string descriptor, ...).
        Usb(usb::Error) => "usb: {}",
    }
}

/// Why a function cannot be bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Bind {
    /// No interface with the NCM class triple in Linux's table.
    NotNcm,
    /// An NCM/MBIM function whose MBIM altsetting is preferred
    /// (`cdc_ncm_select_altsetting`).
    MbimPreferred,
    /// "CDC Union missing and no IAD found", or the union names an
    /// interface the configuration does not have.
    NoDataInterface,
    /// "NCM or ECM functional descriptors missing".
    MissingFunctionalDescriptors,
    /// A duplicated header or Ethernet descriptor (`cdc_parse_cdc_header`
    /// `-EINVAL`); the subtype.
    DuplicateDescriptor(u8),
    /// "failed to collect endpoints": no bulk IN/OUT on the data
    /// altsetting, or no notification endpoint with `FLAG_LINK_INTR`.
    MissingEndpoints,
    /// "failed to get mac address": `iMACAddress` is not 12 hex digits.
    BadMacAddress,
}

impl fmt::Display for Bind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotNcm => f.write_str("no NCM communication interface"),
            Self::MbimPreferred => f.write_str("MBIM altsetting preferred"),
            Self::NoDataInterface => f.write_str("CDC Union missing and no IAD found"),
            Self::MissingFunctionalDescriptors => {
                f.write_str("NCM or ECM functional descriptors missing")
            }
            Self::DuplicateDescriptor(s) => write!(f, "duplicate CDC descriptor {s:#04x}"),
            Self::MissingEndpoints => f.write_str("failed to collect endpoints"),
            Self::BadMacAddress => f.write_str("failed to get mac address"),
        }
    }
}

impl From<Bind> for Error {
    #[inline]
    fn from(b: Bind) -> Self {
        Self::Device(Fault::Bind(b))
    }
}

/// The device left the bus: `Error::Device(Fault::Disconnected)`.
pub const DISCONNECTED: Error = Error::Device(Fault::Disconnected);

impl Wait {
    /// A USB core error during `self`, re-labelled with this driver's
    /// [`Wait`] where it names a wait or a transfer.
    #[must_use]
    pub fn usb(self, e: usb::Error) -> Error {
        match e {
            usb::Error::Timeout { timeout, .. } => Error::Timeout {
                waiting_for: self,
                timeout,
            },
            usb::Error::Gone => Error::Gone,
            usb::Error::Device(usb::Fault::Disconnected) => DISCONNECTED,
            usb::Error::Device(usb::Fault::Transfer { error, .. }) => self.transfer(error),
            usb::Error::Invalid(usb::Invalid::BufferTooSmall { need, have }) => {
                Invalid::BufferTooSmall { need, have }.into()
            }
            e => Fault::Usb(e).into(),
        }
    }
    /// A host transfer error during `self`.
    #[must_use]
    pub const fn transfer(self, e: TransferError) -> Error {
        match e {
            TransferError::Disconnected => DISCONNECTED,
            TransferError::ControllerGone => Error::Gone,
            TransferError::Timeout(t) => Error::Timeout {
                waiting_for: self,
                timeout: t,
            },
            TransferError::Unsupported => Error::Unsupported(Unsupported::Host),
            e => Error::Device(Fault::Transfer {
                error: e,
                during: self,
            }),
        }
    }
}

/// Questions the bind sequence asks of an [`Error`].
pub trait ErrorExt {
    /// The device or the host is gone; retrying is pointless.
    fn is_gone(&self) -> bool;
    /// Was it a stall (`-EPIPE`)?
    fn is_stall(&self) -> bool;
}

impl ErrorExt for Error {
    #[inline]
    fn is_gone(&self) -> bool {
        matches!(self, Self::Gone | Self::Device(Fault::Disconnected))
    }
    #[inline]
    fn is_stall(&self) -> bool {
        matches!(
            self,
            Self::Device(Fault::Transfer {
                error: TransferError::Stall,
                ..
            })
        )
    }
}
