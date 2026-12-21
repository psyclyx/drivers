//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote thermal operation.
        Exchange => "Remote thermal operation",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid controller state.
        State => "Invalid controller state",
        /// Insufficient packet or device storage.
        Storage => "Insufficient packet or device storage",
        /// Request encoding.
        Request(qmi::ServiceError) => "Request encoding {:?}",
        /// Invalid thermal device name.
        Name => "Invalid thermal device name",
        /// Unknown device or unsupported operation.
        Device => "Unknown device or unsupported operation",
        /// Invalid or indistinguishable trip points.
        Limits => "Invalid or indistinguishable trip points",
        /// Vote exceeds the device maximum.
        Level => "Vote exceeds the device maximum",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Transport(hw::Kind) => "Thermal transport {:?}",
        /// Malformed thermal packet.
        Frame(qmi::ServiceError) => "Thermal packet {:?}",
        /// Remote operation rejected.
        Status(qmi::Status) => "Thermal service status {:?}",
        /// Missing or ambiguous thermal inventory.
        Inventory => "Missing or ambiguous thermal inventory",
        /// Missing or unrepresentable temperature.
        Temperature => "Missing or unrepresentable temperature",
        /// Mitigation level exceeds the advertised maximum.
        Level => "Mitigation level exceeds the advertised maximum",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const DEVICE: Error = Error::Invalid(Invalid::Device);
pub(crate) const LIMITS: Error = Error::Invalid(Invalid::Limits);
pub(crate) const INVENTORY: Error = Error::Device(Fault::Inventory);
pub(crate) const TEMPERATURE: Error = Error::Device(Fault::Temperature);
pub(crate) const LEVEL: Error = Error::Device(Fault::Level);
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
