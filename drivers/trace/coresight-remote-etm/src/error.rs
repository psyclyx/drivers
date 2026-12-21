//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote trace source reply.
        Set => "Remote trace source reply",
    }
    /// Request errors.
    pub enum Invalid {
        /// Service instance exceeds 24 bits.
        Instance(u32) => "invalid service instance {}",
        /// Mismatched or unavailable server.
        Server => "Mismatched or unavailable server",
        /// Invalid trace session transition.
        State => "Invalid trace session transition",
        /// Poll interval and timeout must be positive.
        Bound => "Poll interval and timeout must be positive",
    }
    /// Device faults.
    pub enum Fault {
        /// QMI transport failure.
        Channel(ipc::qmi::Error) => "QMI {}",
        /// Malformed response.
        Reply(qmi::ServiceError) => "reply {:?}",
        /// Remote service rejected the request.
        Rejected(qmi::Status) => "service {:?}",
    }
}
pub(crate) fn channel(e: ipc::qmi::Error) -> Error {
    match e {
        ipc::qmi::Error::Gone => Error::Gone,
        ipc::qmi::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Set,
            timeout,
        },
        _ => Fault::Channel(e).into(),
    }
}
