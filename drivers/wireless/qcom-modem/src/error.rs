//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Modem service acknowledgement.
        Exchange => "Modem service acknowledgement",
        /// Modem service completion.
        Deferred => "Modem service completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Service or command out of sequence.
        State => "Service or command out of sequence",
        /// Invalid command fields.
        Config => "Invalid command fields",
        /// Insufficient packet storage.
        Storage => "Insufficient packet storage",
        /// Invalid request.
        Request(qmi::ServiceError) => "Invalid request {:?}",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "QMI endpoint {:?}",
        /// Invalid service payload.
        Frame(qmi::ServiceError) => "Service packet {:?}",
        /// Command rejected.
        Status(qmi::Status) => "Modem status {:?}",
        /// Response contradicts a correlated event.
        Conflict => "Response contradicts a correlated event",
        /// Unexpected identifier or length.
        Mismatch => "Unexpected identifier or length",
        /// Service changed during the transaction.
        Changed => "Service changed during the transaction",
        /// Caller capacity exceeded.
        Overflow => "Caller capacity exceeded",
        /// Deferred service failure.
        Deferred(u16) => "Deferred failure {}",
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
pub(crate) const MISMATCH: Error = Error::Device(Fault::Mismatch);
pub(crate) const CHANGED: Error = Error::Device(Fault::Changed);
pub(crate) const CONFLICT: Error = Error::Device(Fault::Conflict);
