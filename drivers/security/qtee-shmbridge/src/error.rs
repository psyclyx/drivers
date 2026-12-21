//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in the current bridge state.
        State => "Operation invalid in the current bridge state",
        /// Invalid pool alignment or size.
        Pool => "Invalid pool alignment or size",
        /// Empty or overflowing allocation.
        Size => "Empty or overflowing allocation",
        /// No free mapping, allocation slot or contiguous range.
        Space => "No free mapping, allocation slot or contiguous range",
        /// Invalid bridge descriptor.
        Policy(scm::Invalid) => "Bridge descriptor {:?}",
        /// Overlapping physical region.
        Overlap => "Overlapping physical region",
        /// Unknown or stale lease or handle.
        Stale => "Unknown or stale lease or handle",
        /// Active mappings or allocations remain.
        Active => "Active mappings or allocations remain",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Firmware lacks the shared-memory bridge.
        Bridge => "Firmware lacks the shared-memory bridge",
    }
    /// Device faults.
    pub enum Fault {
        /// Monitor failed.
        Transport(hw::Kind) => "Monitor transport {:?}",
        /// Bridge service rejected the request.
        Service(u64) => "Bridge status {:#x}",
        /// Firmware returned a duplicate handle.
        Handle(u64) => "Duplicate bridge handle {:#x}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const STALE: Error = Error::Invalid(Invalid::Stale);
pub(crate) fn descriptor(e: scm::Error) -> Error {
    match e {
        scm::Error::Invalid(i) => Error::Invalid(Invalid::Policy(i)),
        _ => Error::Device(Fault::Transport(e.kind())),
    }
}
pub(crate) fn transport(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
