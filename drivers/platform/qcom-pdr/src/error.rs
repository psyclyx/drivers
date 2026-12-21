//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Service registry operation.
        Lookup => "Service registry operation",
        /// Service notification exchange.
        Listener => "Service notification exchange",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid service phase.
        State => "Invalid service phase",
        /// Insufficient packet or acknowledgement storage.
        Storage => "Insufficient packet or acknowledgement storage",
        /// Invalid domain or service name.
        Name => "Invalid domain or service name",
        /// Domain cache too small.
        Capacity(u16) => "Need storage for {} domains",
        /// Invalid service request.
        Request(qmi::ServiceError) => "Request encoding {:?}",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint error.
        Transport(hw::Kind) => "PDR transport {:?}",
        /// Malformed service packet.
        Frame(qmi::ServiceError) => "Service packet {:?}",
        /// Command rejected.
        Status(qmi::Status) => "PDR status {:?}",
        /// Database changed during lookup.
        Revision => "Database changed during lookup",
        /// Malformed or inconsistent lookup page.
        Page => "Malformed or inconsistent lookup page",
        /// Acknowledgement queue full.
        Overflow => "Acknowledgement queue full",
        /// Conflicting listener response.
        Listener => "Conflicting listener response",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const NAME: Error = Error::Invalid(Invalid::Name);
pub(crate) const PAGE: Error = Error::Device(Fault::Page);
pub(crate) const REVISION: Error = Error::Device(Fault::Revision);
pub(crate) const LISTENER: Error = Error::Device(Fault::Listener);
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
