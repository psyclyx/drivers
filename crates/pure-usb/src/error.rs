//! Errors the core reports to its caller.

use core::fmt;

use pure_hw::{Timeout, WaitError};

use crate::host::TransferError;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the core was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The host controller is gone (its registers read all ones).
    ControllerGone,
    /// The device left the bus (a port read no longer shows it connected,
    /// or the host reported a disconnect).
    Disconnected,
    /// A transfer failed in a way the protocol describes (stall, babble,
    /// transaction error); the request that failed is in `during`.
    Transfer {
        /// The failure.
        error: TransferError,
        /// What the core was doing.
        during: Wait,
    },
    /// The device answered but with something the core cannot use (a
    /// descriptor of the wrong type, an invalid `bMaxPacketSize0`, a device
    /// descriptor that changed speed on reset, `EMSGSIZE`/`EPROTO`/`ENODATA`
    /// in Linux's words).
    Protocol(Protocol),
    /// Enumeration failed after every retry (`hub_port_connect`: "unable to
    /// enumerate USB device").
    EnumerationFailed,
    /// The port could not be enabled after `PORT_RESET_TRIES` resets
    /// (`hub_port_reset`: "Cannot enable. Maybe the USB cable is bad?").
    PortNotEnabled,
    /// The connection did not debounce within `HUB_DEBOUNCE_TIMEOUT`
    /// ("connect-debounce failed").
    DebounceFailed,
    /// A hub whose descriptor the core refuses ("hub has too many ports!",
    /// "hub doesn't have any ports!", a bad interface).
    BadHub(BadHub),
    /// The caller passed something the core cannot use.
    Invalid(Invalid),
    /// A feature this crate does not implement.
    Unsupported(Unsupported),
}

/// What a wait or a failing transfer was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A port reset to complete (`hub_port_wait_reset`).
    PortReset,
    /// A connection to debounce (`hub_port_debounce`).
    Debounce,
    /// GET_STATUS(port) (`get_port_status`).
    PortStatus,
    /// GET_STATUS(hub).
    HubStatus,
    /// SET/CLEAR_FEATURE(port).
    PortFeature,
    /// The hub descriptor.
    HubDescriptor,
    /// SET_HUB_DEPTH.
    HubDepth,
    /// The device to be enabled on the host (Enable Slot + Address Device
    /// with BSR).
    EnableDevice,
    /// SET_ADDRESS / Address Device.
    SetAddress,
    /// The first device-descriptor read (8 or 64 bytes).
    DeviceDescriptorFirst,
    /// The full device descriptor.
    DeviceDescriptor,
    /// The configuration descriptor.
    ConfigDescriptor,
    /// The BOS descriptor set.
    BosDescriptor,
    /// A string descriptor.
    StringDescriptor,
    /// GET_STATUS(device).
    DeviceStatus,
    /// SET_CONFIGURATION.
    SetConfiguration,
    /// SET_INTERFACE.
    SetInterface,
    /// SET_SEL.
    SetSel,
    /// SET_ISOCH_DELAY.
    SetIsochDelay,
    /// The host to update endpoint 0's max packet size.
    Ep0MaxPacket,
    /// The host to configure the endpoints (Configure Endpoint).
    ConfigureEndpoints,
    /// CLEAR_FEATURE(ENDPOINT_HALT) and the host-side endpoint reset.
    ClearHalt,
    /// A bulk or interrupt transfer the caller waited on.
    Transfer,
    /// A class request of a class driver.
    ClassRequest,
    /// The hub's status-change interrupt transfer.
    HubIrq,
    /// A mass-storage Command Block Wrapper on bulk OUT.
    StorageCommand,
    /// A mass-storage data stage.
    StorageData,
    /// A mass-storage Command Status Wrapper on bulk IN.
    StorageStatus,
    /// Bulk-Only Mass Storage Reset and its halt clearing.
    StorageReset,
}

/// What the device said that the core could not accept.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// GET_DESCRIPTOR returned a descriptor of the wrong type (Linux
    /// `-ENODATA`).
    WrongDescriptorType {
        /// Expected bDescriptorType.
        expected: u8,
        /// Received.
        got: u8,
    },
    /// A descriptor came back shorter than its fixed size (`-EMSGSIZE`).
    ShortDescriptor {
        /// Bytes needed.
        need: u16,
        /// Bytes received.
        got: u16,
    },
    /// `bMaxPacketSize0` is not a value the speed allows
    /// (`hub_port_init`: "Invalid ep0 maxpacket").
    InvalidEp0MaxPacket(u8),
    /// The first descriptor read returned no usable `bMaxPacketSize0`
    /// (`get_bMaxPacketSize0`: `-EPROTO`).
    NoMaxPacket0,
    /// The device changed speed across a reset ("device reset changed speed!").
    SpeedChanged,
    /// A SuperSpeed device whose descriptor says `bcdUSB < 0x0300` ("got a
    /// wrong device descriptor, warm reset device").
    NotReallySuperSpeed,
    /// `bNumConfigurations == 0` without `FORCE_ONE_CONFIG` ("no configurations").
    NoConfigurations,
    /// A configuration descriptor the parser rejected.
    InvalidConfiguration,
    /// A bus-powered hub on a port that cannot supply it ("can't connect
    /// bus-powered hub to this port").
    BusPoweredHubOnBusPower,
    /// A SET_ADDRESS the device did not take ("device not accepting address").
    AddressRejected,
    /// A Bulk-Only command ended in a transport error: no CSW, a CSW
    /// with the wrong tag or signature, a status above 2, or a phase
    /// error (`USB_STOR_TRANSPORT_ERROR`). Reset recovery has been run.
    StorageTransport,
}

/// Why a hub cannot be driven (`hub_configure`/`hub_descriptor_is_sane`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BadHub {
    /// `bNbrPorts` above `USB_MAXCHILDREN` (31) or `USB_SS_MAXPORTS` (15).
    TooManyPorts(u8),
    /// `bNbrPorts == 0`.
    NoPorts,
    /// Not one interrupt IN endpoint, or an unknown subclass.
    BadInterface,
    /// The hub descriptor did not parse after three tries.
    BadDescriptor,
}

/// Arguments the core rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for its purpose.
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
    /// A port number outside `1..=ports`.
    Port(u8),
    /// A device handle the host does not know.
    Device(u8),
    /// An endpoint the device has not configured.
    Endpoint(u8),
    /// More endpoints or devices than the host was given memory for.
    OutOfSlots,
}

/// Features not implemented.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// Isochronous endpoints.
    Isochronous,
    /// Bulk streams.
    Streams,
    /// A transaction translator path this host cannot express.
    TransactionTranslator,
    /// The host controller cannot do this.
    Host,
}

impl From<Invalid> for Error {
    fn from(i: Invalid) -> Self {
        Self::Invalid(i)
    }
}
impl From<Protocol> for Error {
    fn from(p: Protocol) -> Self {
        Self::Protocol(p)
    }
}
impl From<Unsupported> for Error {
    fn from(u: Unsupported) -> Self {
        Self::Unsupported(u)
    }
}
impl From<BadHub> for Error {
    fn from(b: BadHub) -> Self {
        Self::BadHub(b)
    }
}

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Self::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Self::ControllerGone,
        }
    }
    /// A [`Timeout`] from waiting for `what`.
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Self::Timeout {
            waiting_for: what,
            timeout,
        }
    }
    /// A transfer error during `what`; a host-reported disconnect or
    /// controller loss maps to the matching top-level variant.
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
    /// Linux `-ENODEV`: the device is gone and retrying is pointless
    /// (`hub_port_init`: `if (retval != -ENODEV) dev_err(..)`).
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
    /// Was it a timeout (`-ETIMEDOUT`)?
    #[must_use]
    pub const fn is_timeout(&self) -> bool {
        matches!(self, Self::Timeout { .. })
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::PortReset => "port reset to complete",
            Self::Debounce => "connection to debounce",
            Self::PortStatus => "GET_STATUS(port)",
            Self::HubStatus => "GET_STATUS(hub)",
            Self::PortFeature => "SET/CLEAR_FEATURE(port)",
            Self::HubDescriptor => "the hub descriptor",
            Self::HubDepth => "SET_HUB_DEPTH",
            Self::EnableDevice => "the host to enable the device",
            Self::SetAddress => "SET_ADDRESS",
            Self::DeviceDescriptorFirst => "the first device descriptor read",
            Self::DeviceDescriptor => "the device descriptor",
            Self::ConfigDescriptor => "the configuration descriptor",
            Self::BosDescriptor => "the BOS descriptor",
            Self::StringDescriptor => "a string descriptor",
            Self::DeviceStatus => "GET_STATUS(device)",
            Self::SetConfiguration => "SET_CONFIGURATION",
            Self::SetInterface => "SET_INTERFACE",
            Self::SetSel => "SET_SEL",
            Self::SetIsochDelay => "SET_ISOCH_DELAY",
            Self::Ep0MaxPacket => "the host to update ep0 max packet",
            Self::ConfigureEndpoints => "the host to configure endpoints",
            Self::ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
            Self::Transfer => "a transfer to complete",
            Self::ClassRequest => "a class request",
            Self::HubIrq => "the hub status-change transfer",
            Self::StorageCommand => "the mass-storage CBW",
            Self::StorageData => "the mass-storage data stage",
            Self::StorageStatus => "the mass-storage CSW",
            Self::StorageReset => "the Bulk-Only reset",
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
            Self::Protocol(p) => write!(f, "protocol: {p:?}"),
            Self::EnumerationFailed => f.write_str("unable to enumerate USB device"),
            Self::PortNotEnabled => f.write_str("cannot enable port (bad cable?)"),
            Self::DebounceFailed => f.write_str("connect-debounce failed"),
            Self::BadHub(b) => write!(f, "hub refused: {b:?}"),
            Self::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Self::Unsupported(u) => write!(f, "unsupported: {u:?}"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's [`Error`].
pub type Result<T> = core::result::Result<T, Error>;
