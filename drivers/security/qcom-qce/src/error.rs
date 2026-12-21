//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// QCE result completion.
        Transfer => "QCE result completion",
        /// QCE idle.
        Idle => "QCE idle",
    }
    /// Request errors.
    pub enum Invalid {
        /// QCE state disallows this operation.
        State => "QCE state disallows this operation",
        /// Invalid BAM pair.
        Pipe(u8) => "invalid pipe pair {}",
        /// Invalid register or DMA aperture.
        Address => "Invalid register or DMA aperture",
        /// Insufficient or unaligned workspace.
        Workspace => "Insufficient or unaligned workspace",
        /// Invalid scatter list.
        Segments => "Invalid scatter list",
        /// Insufficient descriptor slots.
        Capacity => "Insufficient descriptor slots",
        /// Unsafe DMA overlap.
        Overlap => "Unsafe DMA overlap",
        /// Invalid transfer or block length.
        Length => "Invalid transfer or block length",
        /// Invalid key kind or size.
        Key => "Invalid key kind or size",
        /// Invalid cipher combination.
        Mode => "Invalid cipher combination",
        /// Invalid IV or nonce.
        Iv => "Invalid IV or nonce",
        /// Invalid XTS data unit.
        Unit => "Invalid XTS data unit",
        /// Invalid authentication tag.
        Tag => "Invalid authentication tag",
        /// Invalid hash continuation.
        Hash => "Invalid hash continuation",
        /// Invalid packet range.
        Packet => "Invalid packet range",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported QCE revision.
        Revision(u32) => "QCE version {:#x}",
        /// Engine absent.
        Engine(u32) => "missing engines {:#x}",
        /// Hardware key access disabled.
        HardwareKey => "Hardware key access disabled",
    }
    /// Device faults.
    pub enum Fault {
        /// BAM fault.
        Bus(hw::Kind) => "BAM {:?}",
        /// Incomplete DMA transfer.
        Short => "Incomplete DMA transfer",
        /// Authentication rejected.
        Authentication => "Authentication rejected",
        /// QCE operation error.
        Engine{status:u32,detail:u32} => "QCE status {status:#x}, detail {detail:#x}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
