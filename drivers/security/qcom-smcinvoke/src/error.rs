//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// All secure call attempts rejected as busy.
        Busy => "All secure call attempts rejected as busy",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid message geometry or deadline.
        Config => "Invalid message geometry or deadline",
        /// Operation or object class outside the kernel policy.
        Policy => "Operation or object class outside the kernel policy",
        /// Unexpected object transport state.
        State => "Unexpected object transport state",
        /// Absent, stale or incompatible object reference.
        Handle => "Absent, stale or incompatible object reference",
        /// Outstanding references or registrations.
        Active => "Outstanding references or registrations",
        /// Object table has insufficient free entries.
        Table => "Object table has insufficient free entries",
        /// Invalid or overlapping authorized memory.
        Region => "Invalid or overlapping authorized memory",
        /// Invalid object arguments.
        Arguments(qtee::Error) => "Object arguments {:?}",
        /// Buffer capacity or transfer length invalid.
        Size => "Buffer capacity or transfer length invalid",
    }
    /// Device faults.
    pub enum Fault {
        /// Uncertain transport completion.
        Transport(hw::Kind) => "Secure transport {:?}",
        /// QTEE service failure.
        Service(i32) => "Secure service failure {}",
        /// Malformed firmware response.
        Message(qtee::Error) => "QTEE message {:?}",
        /// Unexpected object or inconsistent reference count.
        Reference => "Unexpected object or inconsistent reference count",
        /// Callback or listener budget exceeded.
        Rounds => "Callback or listener budget exceeded",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const POLICY: Error = Error::Invalid(Invalid::Policy);
pub(crate) const HANDLE: Error = Error::Invalid(Invalid::Handle);
pub(crate) const TABLE: Error = Error::Invalid(Invalid::Table);
pub(crate) const SIZE: Error = Error::Invalid(Invalid::Size);
pub(crate) const REFERENCE: Error = Error::Device(Fault::Reference);
pub(crate) fn input(e: qtee::Error) -> Error {
    Error::Invalid(Invalid::Arguments(e))
}
pub(crate) fn message(e: qtee::Error) -> Error {
    Error::Device(Fault::Message(e))
}
pub(crate) fn monitor(e: scm::Error) -> Error {
    match e {
        scm::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Busy,
            timeout,
        },
        scm::Error::Gone => Error::Gone,
        scm::Error::Device(scm::Fault::Transport(k)) => Error::Device(Fault::Transport(k)),
        _ => Error::Device(Fault::Transport(e.kind())),
    }
}
