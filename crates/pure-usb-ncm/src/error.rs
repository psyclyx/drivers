//! Errors the driver reports to its caller.

use core::fmt;

use pure_hw::Timeout;
use pure_usb::host::TransferError;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The host controller is gone.
    ControllerGone,
    /// The device left the bus.
    Disconnected,
    /// A transfer failed (stall, babble, transaction error) during `during`.
    Transfer {
        /// The failure.
        error: TransferError,
        /// What the driver was doing.
        during: Wait,
    },
    /// The function cannot be bound (`cdc_ncm_bind_common` returns
    /// `-ENODEV`).
    Bind(Bind),
    /// Any other USB core error (a malformed string descriptor, ...).
    Usb(pure_usb::Error),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// Something this crate does not implement.
    Unsupported,
}

/// What a wait or a failing transfer was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Wait {
    /// SET_INTERFACE on the data interface.
    SetInterface,
    /// GET_NTB_PARAMETERS.
    NtbParameters,
    /// SET_CRC_MODE.
    CrcMode,
    /// SET_NTB_FORMAT.
    NtbFormat,
    /// SET_NTB_INPUT_SIZE.
    NtbInputSize,
    /// GET/SET_MAX_DATAGRAM_SIZE.
    MaxDatagramSize,
    /// The `iMACAddress` string.
    MacAddress,
    /// SET_ETHERNET_PACKET_FILTER.
    PacketFilter,
    /// CLEAR_FEATURE(ENDPOINT_HALT) on a data or status endpoint.
    ClearHalt,
    /// Cancelling queued transfers.
    Cancel,
    /// Queueing a bulk or interrupt transfer.
    Submit,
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

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Invalid {
    /// A buffer is too short.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as required.
    BufferMisaligned {
        /// Required alignment.
        align: u64,
    },
    /// Negotiated parameters that break an invariant of the data path
    /// (built by hand rather than by [`Ncm::bind`](crate::Ncm::bind)).
    Params,
}

impl From<Invalid> for Error {
    fn from(i: Invalid) -> Self {
        Self::Invalid(i)
    }
}
impl From<Bind> for Error {
    fn from(b: Bind) -> Self {
        Self::Bind(b)
    }
}

impl Error {
    /// A USB core error during `what`, re-labelled with this driver's
    /// [`Wait`] where it names a wait or a transfer.
    #[must_use]
    pub const fn from_usb(what: Wait, e: pure_usb::Error) -> Self {
        match e {
            pure_usb::Error::Timeout { timeout, .. } => Self::Timeout {
                waiting_for: what,
                timeout,
            },
            pure_usb::Error::ControllerGone => Self::ControllerGone,
            pure_usb::Error::Disconnected => Self::Disconnected,
            pure_usb::Error::Transfer { error, .. } => Self::Transfer {
                error,
                during: what,
            },
            pure_usb::Error::Invalid(pure_usb::Invalid::BufferTooSmall { need, have }) => {
                Self::Invalid(Invalid::BufferTooSmall { need, have })
            }
            e => Self::Usb(e),
        }
    }
    /// A host transfer error during `what`.
    #[must_use]
    pub const fn transfer(what: Wait, e: TransferError) -> Self {
        match e {
            TransferError::Disconnected => Self::Disconnected,
            TransferError::ControllerGone => Self::ControllerGone,
            TransferError::Timeout(t) => Self::Timeout {
                waiting_for: what,
                timeout: t,
            },
            e => Self::Transfer {
                error: e,
                during: what,
            },
        }
    }
    /// The device or the host is gone; retrying is pointless.
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        matches!(self, Self::Disconnected | Self::ControllerGone)
    }
    /// Was it a stall (`-EPIPE`)?
    #[must_use]
    pub const fn is_stall(&self) -> bool {
        matches!(
            self,
            Self::Transfer {
                error: TransferError::Stall,
                ..
            }
        )
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::SetInterface => "SET_INTERFACE on the data interface",
            Self::NtbParameters => "GET_NTB_PARAMETERS",
            Self::CrcMode => "SET_CRC_MODE",
            Self::NtbFormat => "SET_NTB_FORMAT",
            Self::NtbInputSize => "SET_NTB_INPUT_SIZE",
            Self::MaxDatagramSize => "GET/SET_MAX_DATAGRAM_SIZE",
            Self::MacAddress => "the MAC address string",
            Self::PacketFilter => "SET_ETHERNET_PACKET_FILTER",
            Self::ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
            Self::Cancel => "transfers to be cancelled",
            Self::Submit => "a transfer to be queued",
        })
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Self::ControllerGone => f.write_str("host controller gone"),
            Self::Disconnected => f.write_str("device disconnected"),
            Self::Transfer { error, during } => write!(f, "{error:?} during {during}"),
            Self::Bind(b) => write!(f, "bind failed: {b:?}"),
            Self::Usb(e) => write!(f, "usb: {e}"),
            Self::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Self::Unsupported => f.write_str("unsupported"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's [`Error`].
pub type Result<T> = core::result::Result<T, Error>;
