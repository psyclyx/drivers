//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Modem administration reply.
        Exchange => "Modem administration reply",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid link or service state.
        State => "Invalid link or service state",
        /// Insufficient packet or table storage.
        Storage => "Insufficient packet or table storage",
        /// Invalid aggregation limits or timings.
        Config => "Invalid aggregation limits or timings",
        /// Unknown, duplicate or reserved interface.
        Interface => "Unknown, duplicate or reserved interface",
        /// Unknown, duplicate or reserved bearer.
        Bearer => "Unknown, duplicate or reserved bearer",
        /// Invalid flow mapping.
        Mapping => "Invalid flow mapping",
        /// Invalid raw IP packet.
        Packet(raw_ip::Error) => "Invalid raw IP packet {:?}",
        /// Packet length or MTU mismatch.
        Length => "Packet length or MTU mismatch",
        /// Publish pending feedback first.
        Pending => "Publish pending feedback first",
        /// Transmit flow is stopped.
        Blocked => "Transmit flow is stopped",
        /// Publish this aggregate first.
        Flush => "Publish this aggregate first",
        /// Invalid service request.
        Request(qmi::ServiceError) => "Request encoding {:?}",
        /// Packet receive rejected, including insufficient destination space.
        Receive => "Receive rejected by packet endpoint",
        /// Output buffer too small.
        Space => "Output buffer too small",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unusable modem data format.
        Format => "Unusable modem data format",
        /// Operation does not match selected control mode.
        Operation => "Operation does not match selected control mode",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "RMNET transport {:?}",
        /// Invalid QMI message.
        Frame(qmi::ServiceError) => "Service packet {:?}",
        /// Command rejected.
        Status(qmi::Status) => "Modem status {:?}",
        /// Invalid MAP frame.
        Map(qmap::Error) => "MAP packet {:?}",
        /// Invalid IP packet.
        Ip(raw_ip::Error) => "IP packet {:?}",
        /// Packet checksum failed.
        Checksum => "Packet checksum failed",
        /// Unknown receiving interface.
        Interface(u8) => "Unknown MAP interface {}",
        /// Unexpected received length.
        Length => "Unexpected received length",
        /// Inconsistent modem response.
        Format => "Inconsistent modem response",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const CONFIG: Error = Error::Invalid(Invalid::Config);
pub(crate) const IFACE: Error = Error::Invalid(Invalid::Interface);
pub(crate) const BEARER: Error = Error::Invalid(Invalid::Bearer);
pub(crate) const PENDING: Error = Error::Invalid(Invalid::Pending);
pub(crate) const FORMAT: Error = Error::Unsupported(Unsupported::Format);
pub(crate) const OP: Error = Error::Unsupported(Unsupported::Operation);
pub(crate) const LENGTH: Error = Error::Device(Fault::Length);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) fn map(e: qmap::Error) -> Error {
    Error::Device(Fault::Map(e))
}
pub(crate) fn ip(e: raw_ip::Error) -> Error {
    Error::Device(Fault::Ip(e))
}
pub(crate) fn packet(e: raw_ip::Error) -> Error {
    Error::Invalid(Invalid::Packet(e))
}
pub(crate) fn frame(e: qmi::ServiceError) -> Error {
    Error::Device(Fault::Frame(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn channel(e: ipc::qmi::Error) -> Error {
    use ipc::qmi::{Error as Link, Fault as Remote, Invalid as Bad};
    match e {
        Link::Invalid(Bad::Encode(qmi::ServiceError::Wire(qmi::Error::Space)) | Bad::Storage) => {
            STORAGE
        }
        Link::Invalid(Bad::Encode(v)) => Error::Invalid(Invalid::Request(v)),
        Link::Invalid(_) => STATE,
        Link::Device(Remote::Message(e)) => frame(e.into()),
        Link::Device(Remote::Transport(k)) => transport(k),
        _ => transport(e),
    }
}
