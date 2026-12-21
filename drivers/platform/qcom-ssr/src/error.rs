//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// GLINK cleanup acknowledgment.
        Cleanup => "GLINK cleanup acknowledgment",
        /// System monitor response.
        Monitor => "System monitor response",
        /// Remote shutdown acknowledgment.
        Shutdown => "Remote shutdown acknowledgment",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this phase.
        State => "Operation invalid in this phase",
        /// Invalid subsystem label.
        Name => "Invalid subsystem label",
        /// Invalid processor index.
        Node => "Invalid processor index",
        /// Unknown processor reference slot.
        User => "Invalid processor reference slot",
        /// Duplicate or invalid route.
        Route => "Duplicate or invalid route",
        /// No matching outstanding operation.
        Ticket => "No matching outstanding operation",
        /// Invalid monitor request.
        Request => "Invalid monitor request",
        /// Insufficient message storage.
        Storage => "Insufficient message storage",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported legacy system monitor command.
        Legacy => "Unsupported legacy system monitor command",
    }
    /// Device faults.
    pub enum Fault {
        /// Packet transport error.
        Transport(hw::Kind) => "Transport error {:?}",
        /// Boot failed after processor quiescence.
        Boot(usize) => "Processor {} failed to boot",
        /// Operation number exhausted.
        Sequence => "Operation number exhausted",
        /// Malformed cleanup or monitor envelope.
        Frame => "Malformed cleanup or monitor envelope",
        /// Malformed SSCTL reply.
        Service(qmi::ServiceError) => "SSCTL response {:?}",
        /// SSCTL command refused.
        Status(qmi::Status) => "SSCTL failure {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const NAME: Error = Error::Invalid(Invalid::Name);
pub(crate) const NODE: Error = Error::Invalid(Invalid::Node);
pub(crate) const TICKET: Error = Error::Invalid(Invalid::Ticket);
pub(crate) const FRAME: Error = Error::Device(Fault::Frame);
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
