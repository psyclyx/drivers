//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// RMTFS request arrival.
        Request => "RMTFS request arrival",
        /// QRTR response publication.
        Reply => "QRTR response publication",
    }
    /// Request errors.
    pub enum Invalid {
        /// Service state.
        State => "Service state",
        /// Invalid profile or wait bound.
        Config => "Invalid profile or wait bound",
        /// Shared region or assignments.
        Memory => "Shared region or assignments",
        /// Packet workspace too small.
        Storage => "Packet workspace too small",
        /// Unmatched completion.
        Job => "Unmatched completion",
        /// Unknown or duplicate caller.
        Caller => "Unknown or duplicate caller",
        /// Unexpected QRTR source.
        Peer => "Unexpected QRTR source",
        /// Missing request header.
        Message => "Missing request header",
    }
    /// Device faults.
    pub enum Fault {
        /// QRTR failure.
        Transport(hw::Kind) => "QRTR {:?}",
        /// Monitor transport failure.
        Monitor(hw::Kind) => "Monitor {:?}",
        /// Assignment status.
        Assign(u64) => "Assignment {:#x}",
        /// Transport returned invalid length.
        Length => "Transport returned invalid length",
        /// Protocol framing failure.
        Codec(qmi::ServiceError) => "QMI {:?}",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const CONFIG: Error = Error::Invalid(Invalid::Config);
pub(crate) const PACKET: Error = Error::Invalid(Invalid::Storage);
pub(crate) const JOB: Error = Error::Invalid(Invalid::Job);
pub(crate) const CALLER: Error = Error::Invalid(Invalid::Caller);
pub(crate) fn monitor(e: scm::Error) -> Error {
    match e {
        scm::Error::Gone => Error::Gone,
        scm::Error::Device(scm::Fault::Service(v)) => Error::Device(Fault::Assign(v)),
        scm::Error::Device(scm::Fault::Transport(k)) => Error::Device(Fault::Monitor(k)),
        _ => Error::Device(Fault::Monitor(e.kind())),
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn codec(e: qmi::ServiceError) -> Error {
    Error::Device(Fault::Codec(e))
}
