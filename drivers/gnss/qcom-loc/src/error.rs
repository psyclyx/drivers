//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// QMI location command.
        Exchange => "QMI location command",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid service state.
        State => "Invalid service state",
        /// Invalid service configuration.
        Config => "Invalid service configuration",
        /// Insufficient packet storage.
        Storage => "Insufficient packet storage",
        /// Invalid request.
        Request(qmi::ServiceError) => "Invalid request {:?}",
        /// Mismatched orbit transfer.
        Transfer => "Mismatched orbit transfer",
        /// Invalid coordinate or measurement.
        Coordinate => "Invalid coordinate or measurement",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "QMI endpoint {:?}",
        /// Invalid service payload.
        Frame(qmi::ServiceError) => "Service packet {:?}",
        /// Command rejected.
        Status(qmi::Status) => "Modem status {:?}",
        /// Deferred firmware error.
        Completion(u32) => "Location service status {}",
        /// Inconsistent completion fields.
        Protocol => "Inconsistent completion fields",
        /// Invalid NMEA sentence.
        Sentence => "Invalid NMEA sentence",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const CONFIG: Error = Error::Invalid(Invalid::Config);
pub(crate) fn frame(e: qmi::ServiceError) -> Error {
    Error::Device(Fault::Frame(e))
}
pub(crate) fn channel(e: ipc::qmi::Error) -> Error {
    use ipc::qmi::{Error as Link, Fault as Remote, Invalid as Bad};
    match e {
        Link::Gone => Error::Gone,
        Link::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Exchange,
            timeout,
        },
        Link::Invalid(Bad::Encode(qmi::ServiceError::Wire(qmi::Error::Space)) | Bad::Storage) => {
            Error::Invalid(Invalid::Storage)
        }
        Link::Invalid(Bad::Encode(v)) => Error::Invalid(Invalid::Request(v)),
        Link::Invalid(_) => STATE,
        Link::Device(Remote::Message(e)) => frame(e.into()),
        Link::Device(Remote::Decode(e)) => frame(e),
        Link::Device(Remote::Transport(k)) => Error::Device(Fault::Transport(k)),
        _ => Error::Device(Fault::Transport(e.kind())),
    }
}
