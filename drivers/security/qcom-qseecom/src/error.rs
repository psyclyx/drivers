//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Every secure call attempt was rejected as busy.
        Busy => "Every secure call attempt was rejected as busy",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid timeout, service table or memory layout.
        Config => "Invalid timeout, service table or memory layout",
        /// Operation conflicts with the QSEE lifecycle.
        State => "Operation conflicts with the QSEE lifecycle",
        /// Absent or stale application handle.
        Handle => "Absent or stale application handle",
        /// Application, command or listener outside the kernel policy.
        Policy => "Application, command or listener outside the kernel policy",
        /// Outstanding application references or registrations.
        Active => "Outstanding application references or registrations",
        /// Command or response length outside the declared signature.
        Length => "Command or response length outside the declared signature",
        /// Invalid or overlapping registered physical extent.
        Region => "Invalid or overlapping registered physical extent",
        /// Reference or generation exhausted.
        Count => "Reference or generation exhausted",
        /// Invalid wire geometry.
        Wire(qtee::Error) => "Invalid wire geometry {:?}",
    }
    /// Device faults.
    pub enum Fault {
        /// Uncertain monitor completion.
        Transport(hw::Kind) => "Secure transport {:?}",
        /// Malformed firmware response.
        Message(qtee::Error) => "Invalid response {:?}",
        /// Application identity changed or conflicts with a live client.
        Identity => "Application identity changed or conflicts with a live client",
        /// Invalid listener continuation.
        Listener => "Invalid listener continuation",
        /// Listener budget exhausted.
        Rounds => "Listener budget exhausted",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const CONFIG: Error = Error::Invalid(Invalid::Config);
pub(crate) const HANDLE: Error = Error::Invalid(Invalid::Handle);
pub(crate) const POLICY: Error = Error::Invalid(Invalid::Policy);
pub(crate) const REGION: Error = Error::Invalid(Invalid::Region);
pub(crate) const LENGTH: Error = Error::Invalid(Invalid::Length);
pub(crate) const COUNT: Error = Error::Invalid(Invalid::Count);
pub(crate) const LISTENER: Error = Error::Device(Fault::Listener);
pub(crate) const IDENTITY: Error = Error::Device(Fault::Identity);
pub(crate) fn wire(e: qtee::Error) -> Error {
    Error::Invalid(Invalid::Wire(e))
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
