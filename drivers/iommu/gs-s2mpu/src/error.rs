//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Invalidation barrier completion.
        Sync => "Invalidation barrier completion",
        /// Protection table invalidation.
        Idle => "Protection table invalidation",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid lifecycle stage.
        State => "Invalid lifecycle stage",
        /// Out of aperture, unaligned or read-only region.
        Range => "Out of aperture, unaligned or read-only region",
        /// Protection does not grant DMA.
        Access => "Protection does not grant DMA",
        /// Different input and output addresses.
        Identity => "Different input and output addresses",
        /// Missing secondary table.
        Table(u8) => "no table for physical GiB {}",
        /// The interval already contains a mapping.
        Overlap => "The interval already contains a mapping",
        /// Unmap crosses an unprotected granule.
        Missing => "Unmap crosses an unprotected granule",
        /// Flush the preceding update first.
        Pending => "Flush the preceding update first",
        /// The old owner still has a fault in hardware.
        FaultPending(u8) => "Drain pending fault for VID {}",
        /// Out-of-sequence table update or retired fault capture.
        Stale => "Stale table update or fault capture",
        /// Invalid context selection.
        Vid => "Invalid context selection",
        /// Unrelated or duplicate domain identifier.
        Binding => "Unrelated or duplicate domain identifier",
        /// Invalid sync topology.
        Sync => "Invalid sync topology",
        /// Permanent deny policy.
        Denied => "Permanent deny policy",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown S2MPU revision.
        Version(u32) => "unsupported revision {:#x}",
        /// Insufficient contexts.
        Contexts => "Insufficient contexts",
    }
    /// Device faults.
    pub enum Fault {
        /// Rejected register write.
        Write(usize) => "write rejected at {:#x}",
        /// Inconsistent fault record.
        Syndrome => "Inconsistent fault record",
    }
}
