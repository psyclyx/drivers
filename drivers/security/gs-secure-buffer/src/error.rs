//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid heap alignment or protection ID.
        Config => "Invalid heap alignment or protection ID",
        /// Invalid buffer length or chunk count.
        Size => "Invalid buffer length or chunk count",
        /// Invalid physical address or secure IOVA.
        Address => "Invalid physical address or secure IOVA",
        /// Overlapping physical chunks or secure windows.
        Overlap => "Overlapping physical chunks or secure windows",
        /// No free lease slot or virtual address space.
        Capacity => "No free lease slot or virtual address space",
        /// Foreign or expired lease.
        Lease => "Foreign or expired lease",
        /// Invalid ownership transition.
        State => "Invalid ownership transition",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Exclusive lending requires Trusty FF-A.
        Protocol => "Exclusive lending requires Trusty FF-A",
        /// Dynamic buffers use an external mapping owner.
        Dynamic => "Dynamic buffers use an external mapping owner",
    }
    /// Device faults.
    pub enum Fault {
        /// Trusty transfer failure.
        Transfer(hw::Kind) => "Trusty transfer failed ({:?})",
        /// Duplicate firmware handle.
        Handle => "Duplicate firmware handle",
    }
}

pub(crate) fn transfer(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Transfer(k).into(),
    }
}
