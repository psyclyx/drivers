//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space on the FastRPC endpoint.
        Send => "Space on the FastRPC endpoint",
        /// FastRPC completion.
        Reply => "FastRPC completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this phase.
        State => "Operation invalid in this phase",
        /// Service is offline or waiting for selective recovery.
        Offline => "FastRPC service unavailable",
        /// Invalid host session.
        Session => "Invalid host session",
        /// Invalid context slot.
        Slot => "Invalid context slot",
        /// Stale or unknown context.
        Ticket => "Stale or unknown context",
        /// Resource is already in use.
        Busy => "Resource is already in use",
        /// Operation outside session authority.
        Authority => "Operation outside session authority",
        /// Invalid or overlapping DMA storage.
        Memory => "Invalid or overlapping DMA storage",
        /// Invalid argument or storage index.
        Argument => "Invalid argument or storage index",
        /// Invalid session file descriptor.
        Descriptor => "Invalid session file descriptor",
        /// Range outside a registered mapping.
        Range => "Range outside a registered mapping",
        /// Insufficient argument or output storage.
        Space => "Insufficient argument or output storage",
        /// Context sequence exhausted.
        Sequence => "Context sequence exhausted",
        /// Invalid process name.
        Name => "Invalid process name",
        /// Invalid FastRPC request.
        Command(fastrpc::Error) => "Invalid FastRPC request {:?}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported by this wire profile.
        Protocol => "Unsupported by this wire profile",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Transport(hw::Kind) => "FastRPC transport {:?}",
        /// Malformed remote message.
        Wire(fastrpc::Error) => "Malformed FastRPC message {:?}",
        /// Invalid packet length.
        Length => "Invalid packet length",
        /// Remote changed host-owned metadata.
        Metadata => "Remote changed host-owned metadata",
        /// Invalid handle release list.
        Release => "Invalid handle release list",
        /// Invalid or overlapping remote mapping.
        Alias => "Invalid or overlapping remote mapping",
        /// Remote method failed.
        Remote(i32) => "FastRPC status {}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const SESSION: Error = Error::Invalid(Invalid::Session);
pub(crate) const SLOT: Error = Error::Invalid(Invalid::Slot);
pub(crate) const TICKET: Error = Error::Invalid(Invalid::Ticket);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const AUTHORITY: Error = Error::Invalid(Invalid::Authority);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const ARG: Error = Error::Invalid(Invalid::Argument);
pub(crate) const FD: Error = Error::Invalid(Invalid::Descriptor);
pub(crate) const RANGE: Error = Error::Invalid(Invalid::Range);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const METADATA: Error = Error::Device(Fault::Metadata);
pub(crate) fn command(e: fastrpc::Error) -> Error {
    Error::Invalid(Invalid::Command(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
