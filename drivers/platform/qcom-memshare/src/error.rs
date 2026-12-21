//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Incoming service request.
        Request => "Incoming service request",
        /// Memshare datagram publication.
        Reply => "Memshare datagram publication",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid server state.
        State => "Invalid server state",
        /// Invalid or duplicate client profile.
        Profile => "Invalid or duplicate client profile",
        /// Insufficient or misaligned SCM scratch.
        Scratch => "Insufficient or misaligned SCM scratch",
        /// Datagram buffer too small.
        Storage => "Datagram buffer too small",
        /// Unknown client.
        Index => "Unknown client",
        /// Invalid region or host page size.
        Range => "Invalid region or host page size",
        /// Missing or mismatched ownership confirmation.
        Resolution => "Missing or mismatched ownership confirmation",
    }
    /// Device faults.
    pub enum Fault {
        /// Datagram endpoint failure.
        Endpoint(hw::Kind) => "Datagram endpoint {:?}",
        /// Response encoding failed.
        Response(qmi::ServiceError) => "Response encoding {:?}",
        /// Endpoint returned a corrupt length.
        Length => "Endpoint returned a corrupt length",
        /// Insufficient contiguous memory.
        Unavailable => "Insufficient contiguous memory",
        /// Overlapping, short or unaligned DMA region.
        Pool => "Overlapping, short or unaligned DMA region",
        /// Assignment rejected.
        Service(u64) => "Assignment rejected {:#x}",
        /// Secure transport failure.
        Monitor(hw::Kind) => "Secure transport {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const PROFILE: Error = Error::Invalid(Invalid::Profile);
pub(crate) const RANGE: Error = Error::Invalid(Invalid::Range);
pub(crate) const INDEX: Error = Error::Invalid(Invalid::Index);
pub(crate) const RESOLUTION: Error = Error::Invalid(Invalid::Resolution);
pub(crate) const SCRATCH: Error = Error::Invalid(Invalid::Scratch);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const POOL: Error = Error::Device(Fault::Pool);
pub(crate) const MEMORY: Error = Error::Device(Fault::Unavailable);
pub(crate) fn endpoint(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Error::Device(Fault::Endpoint(kind)),
    }
}
pub(crate) fn monitor(e: scm::Error) -> Error {
    match e {
        scm::Error::Gone => Error::Gone,
        scm::Error::Device(scm::Fault::Transport(k)) => Error::Device(Fault::Monitor(k)),
        _ => Error::Device(Fault::Monitor(e.kind())),
    }
}
