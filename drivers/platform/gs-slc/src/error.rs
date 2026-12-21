//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Inactive or uncertain cache service.
        State => "Inactive or uncertain cache service",
        /// Invalid partition size or memory attribute.
        Config => "Invalid partition size or memory attribute",
        /// Stale or unallocated identifier.
        Handle => "Stale or unallocated identifier",
        /// Cannot change physical mapping or allocation priority.
        Attribute => "Cannot change physical mapping or allocation priority",
        /// Resources still allocated.
        Busy => "Resources still allocated",
        /// Unknown PMON event or accumulator.
        Counter => "Unknown PMON event or accumulator",
        /// Wrong PMON accumulator size.
        Buffer => "Wrong PMON accumulator size",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported partition service version.
        Version(u32) => "SLC version {:#x}",
        /// Counter storage too small.
        Capacity(u32) => "PMON needs {} counters",
    }
    /// Device faults.
    pub enum Fault {
        /// ACPM transport failure.
        Transport(hw::Kind) => "ACPM {:?}",
        /// Firmware error.
        Status(i32) => "SLC status {}",
        /// Malformed response.
        Reply(u32) => "SLC response {:#x}",
        /// Resource already in use.
        Duplicate(u32) => "Duplicate ID {}",
    }
}
pub(crate) fn bus(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
