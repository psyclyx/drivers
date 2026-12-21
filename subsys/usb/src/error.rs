//! Errors the core reports to its caller: the shared [`hw::Error`] shape
//! with this crate's vocabulary.
//!
//! | Kind | Here |
//! |------|------|
//! | `Timeout { waiting_for, .. }` | a bounded wait or a transfer the core waited on ([`Wait`] names it) |
//! | `Gone` | the host controller is gone (its registers read all ones) |
//! | `Invalid(_)` | the caller passed something the core cannot use ([`Invalid`]) |
//! | `Unsupported(_)` | a feature this crate does not implement ([`Unsupported`]) |
//! | `Device(_)` | the device or bus misbehaved ([`Fault`]): it left, a transfer failed, it said something unusable, enumeration gave up |
//!
//! [`ErrorExt`] adds the questions Linux asks of an errno (`-ENODEV`,
//! `-EPIPE`, `-ETIMEDOUT`) as methods, and
//! [`TransferError::during`] turns a host's transfer status into an
//! [`Error`] naming what the core was doing.

use core::fmt;

use crate::host::TransferError;

hw::errors! {
    /// What a wait or a failing transfer was for.
    pub enum Wait {
        /// `hub_port_wait_reset`.
        PortReset => "port reset to complete",
        /// `hub_port_debounce`.
        Debounce => "connection to debounce",
        /// `get_port_status`.
        PortStatus => "GET_STATUS(port)",
        /// GET_STATUS(hub).
        HubStatus => "GET_STATUS(hub)",
        /// SET/CLEAR_FEATURE(port).
        PortFeature => "SET/CLEAR_FEATURE(port)",
        /// The hub descriptor.
        HubDescriptor => "the hub descriptor",
        /// SET_HUB_DEPTH.
        HubDepth => "SET_HUB_DEPTH",
        /// Enable Slot + Address Device with BSR.
        EnableDevice => "the host to enable the device",
        /// SET_ADDRESS / Address Device.
        SetAddress => "SET_ADDRESS",
        /// The first device-descriptor read (8 or 64 bytes).
        DeviceDescriptorFirst => "the first device descriptor read",
        /// The full device descriptor.
        DeviceDescriptor => "the device descriptor",
        /// The configuration descriptor.
        ConfigDescriptor => "the configuration descriptor",
        /// The BOS descriptor set.
        BosDescriptor => "the BOS descriptor",
        /// A string descriptor.
        StringDescriptor => "a string descriptor",
        /// GET_STATUS(device).
        DeviceStatus => "GET_STATUS(device)",
        /// SET_CONFIGURATION.
        SetConfiguration => "SET_CONFIGURATION",
        /// SET_INTERFACE.
        SetInterface => "SET_INTERFACE",
        /// SET_SEL.
        SetSel => "SET_SEL",
        /// SET_ISOCH_DELAY.
        SetIsochDelay => "SET_ISOCH_DELAY",
        /// The host to update endpoint 0's max packet size.
        Ep0MaxPacket => "the host to update ep0 max packet",
        /// The host to configure the endpoints (Configure Endpoint).
        ConfigureEndpoints => "the host to configure endpoints",
        /// CLEAR_FEATURE(ENDPOINT_HALT) and the host-side endpoint reset.
        ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
        /// A bulk or interrupt transfer the caller waited on.
        Transfer => "a transfer to complete",
        /// A class request of a class driver.
        ClassRequest => "a class request",
        /// The hub's status-change interrupt transfer.
        HubIrq => "the hub status-change transfer",
        /// A mass-storage Command Block Wrapper on bulk OUT.
        StorageCommand => "the mass-storage CBW",
        /// A mass-storage data stage.
        StorageData => "the mass-storage data stage",
        /// A mass-storage Command Status Wrapper on bulk IN.
        StorageStatus => "the mass-storage CSW",
        /// Bulk-Only Mass Storage Reset and its halt clearing.
        StorageReset => "the Bulk-Only reset",
        /// The host to disable a device (Disable Slot), where Linux
        /// ignores the result.
        DisableDevice => "the host to disable the device",
        /// The host to reset a device after a port reset, where Linux
        /// ignores the result.
        ResetDevice => "the host to reset the device",
        /// Cancelling transfers (`usb_kill_urb`) after a timeout.
        Cancel => "transfers to be cancelled",
    }
    /// Arguments the core rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as required.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A port number outside `1..=ports`.
        Port(u8) => "no port {}",
        /// A device handle the host does not know.
        Device(u8) => "no device {}",
        /// An endpoint the device has not configured.
        Endpoint(u8) => "endpoint {:#04x} not configured",
        /// More endpoints or devices than the host was given memory for.
        OutOfSlots => "out of device slots",
    }
    /// Features not implemented.
    pub enum Unsupported {
        /// Isochronous endpoints.
        Isochronous => "isochronous endpoints",
        /// Bulk streams.
        Streams => "bulk streams",
        /// Unsupported depth or inconsistent route, parent or TT records.
        Topology => "invalid USB topology",
        /// A transaction translator path this host cannot express.
        TransactionTranslator => "this transaction translator path",
        /// The host controller cannot do this.
        Host => "the host controller cannot do this",
    }
    /// What the device or the bus did wrong.
    pub enum Fault {
        /// The device left the bus (a port read no longer shows it
        /// connected, or the host reported a disconnect; Linux `-ENODEV`).
        Disconnected => "device disconnected",
        /// A transfer failed in a way the protocol describes (stall,
        /// babble, transaction error) during `during`.
        Transfer { error: TransferError, during: Wait } => "{error} during {during}",
        /// The device answered with something the core cannot use.
        Protocol(Protocol) => "{}",
        /// Enumeration failed after every retry (`hub_port_connect`:
        /// "unable to enumerate USB device").
        EnumerationFailed => "unable to enumerate USB device",
        /// The port could not be enabled after `PORT_RESET_TRIES` resets
        /// (`hub_port_reset`: "Cannot enable. Maybe the USB cable is bad?").
        PortNotEnabled => "cannot enable port (bad cable?)",
        /// The connection did not debounce within `HUB_DEBOUNCE_TIMEOUT`
        /// ("connect-debounce failed").
        DebounceFailed => "connect-debounce failed",
        /// A hub whose descriptor the core refuses.
        BadHub(BadHub) => "hub refused: {}",
    }
}

/// What the device said that the core could not accept.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// GET_DESCRIPTOR returned a descriptor of the wrong type.
    WrongDescriptorType {
        /// Expected bDescriptorType.
        expected: u8,
        /// Received.
        got: u8,
    },
    /// A descriptor came back shorter than its fixed size.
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
    /// (`get_bMaxPacketSize0`).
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

impl fmt::Display for Protocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WrongDescriptorType { expected, got } => {
                write!(f, "descriptor type {got:#04x}, expected {expected:#04x}")
            }
            Self::ShortDescriptor { need, got } => {
                write!(f, "descriptor of {got} bytes, need {need}")
            }
            Self::InvalidEp0MaxPacket(m) => write!(f, "invalid ep0 maxpacket {m}"),
            Self::NoMaxPacket0 => f.write_str("no usable bMaxPacketSize0"),
            Self::SpeedChanged => f.write_str("device reset changed speed"),
            Self::NotReallySuperSpeed => f.write_str("SuperSpeed device with bcdUSB < 3.0"),
            Self::NoConfigurations => f.write_str("no configurations"),
            Self::InvalidConfiguration => f.write_str("invalid configuration descriptor"),
            Self::BusPoweredHubOnBusPower => {
                f.write_str("bus-powered hub on a port that cannot power it")
            }
            Self::AddressRejected => f.write_str("device not accepting address"),
            Self::StorageTransport => f.write_str("Bulk-Only transport error"),
        }
    }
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

impl fmt::Display for BadHub {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooManyPorts(n) => write!(f, "{n} ports is too many"),
            Self::NoPorts => f.write_str("no ports"),
            Self::BadInterface => f.write_str("bad hub interface"),
            Self::BadDescriptor => f.write_str("hub descriptor unreadable"),
        }
    }
}

impl From<Protocol> for Error {
    #[inline]
    fn from(p: Protocol) -> Self {
        Self::Device(Fault::Protocol(p))
    }
}

impl From<BadHub> for Error {
    #[inline]
    fn from(b: BadHub) -> Self {
        Self::Device(Fault::BadHub(b))
    }
}

/// The device left the bus: `Error::Device(Fault::Disconnected)`.
pub const DISCONNECTED: Error = Error::Device(Fault::Disconnected);

impl TransferError {
    /// This transfer status as an [`Error`] of the core while it was doing
    /// `what`: a host-reported disconnect is [`Fault::Disconnected`], a
    /// controller loss [`Error::Gone`], a timeout a
    /// `Timeout { waiting_for: what }`, anything else
    /// [`Fault::Transfer`].
    #[inline]
    #[must_use]
    pub const fn during(self, what: Wait) -> Error {
        match self {
            Self::Disconnected => DISCONNECTED,
            Self::ControllerGone => Error::Gone,
            Self::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            error => Error::Device(Fault::Transfer {
                error,
                during: what,
            }),
        }
    }
}

/// The questions Linux asks of an errno, as methods on [`Error`].
pub trait ErrorExt {
    /// The device or the host is gone and retrying is pointless (Linux
    /// `-ENODEV`/`-ESHUTDOWN`; `hub_port_init`: `if (retval != -ENODEV)`).
    fn is_gone(&self) -> bool;
    /// A transfer stalled (`-EPIPE`).
    fn is_stall(&self) -> bool;
    /// A wait or transfer timed out (`-ETIMEDOUT`).
    fn is_timeout(&self) -> bool;
    /// The failed transfer's status, if the error is a transfer failure.
    fn transfer_error(&self) -> Option<TransferError>;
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
    #[inline]
    fn is_timeout(&self) -> bool {
        matches!(self, Self::Timeout { .. })
    }
    #[inline]
    fn transfer_error(&self) -> Option<TransferError> {
        match self {
            Self::Device(Fault::Transfer { error, .. }) => Some(*error),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::{Kind, Timeout};
    use std::string::ToString;

    #[test]
    fn transfer_statuses_map_to_kinds() {
        assert_eq!(
            TransferError::Disconnected.during(Wait::Transfer),
            DISCONNECTED
        );
        assert_eq!(
            TransferError::ControllerGone.during(Wait::Transfer),
            Error::Gone
        );
        let t = Timeout::new(core::time::Duration::from_millis(5));
        assert_eq!(
            TransferError::Timeout(t).during(Wait::SetAddress),
            Error::Timeout {
                waiting_for: Wait::SetAddress,
                timeout: t
            }
        );
        let e = TransferError::Stall.during(Wait::ClearHalt);
        assert!(e.is_stall() && !e.is_gone() && e.kind() == Kind::Device);
        assert_eq!(e.transfer_error(), Some(TransferError::Stall));
        assert_eq!(
            e.to_string(),
            "endpoint stalled during CLEAR_FEATURE(ENDPOINT_HALT)"
        );
        assert!(DISCONNECTED.is_gone() && Error::Gone.is_gone());
        let p: Error = Protocol::NoConfigurations.into();
        assert_eq!(p.to_string(), "no configurations");
    }

    #[test]
    fn transfer_kind_agrees_with_during() {
        let t = Timeout::new(core::time::Duration::from_millis(5));
        for e in [
            TransferError::Stall,
            TransferError::TransactionError,
            TransferError::Babble,
            TransferError::Timeout(t),
            TransferError::Cancelled,
            TransferError::Disconnected,
            TransferError::ControllerGone,
            TransferError::Busy,
            TransferError::Host(4),
            TransferError::Unsupported,
        ] {
            assert_eq!(e.kind(), e.during(Wait::Transfer).kind(), "{e:?}");
        }
    }
}
