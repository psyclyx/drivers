//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Conflicting names or physical data extents.
        Overlap => "duplicate name or overlapping memory",
        /// Existing firmware policy requires encryption.
        Encryption => "incompatible encryption policy",
        /// CPU capture count, alignment, access or offset is invalid.
        Command => "invalid CPU capture command",
        /// Operation incompatible with publication state.
        State => "Operation incompatible with publication state",
        /// IMEM mapping does not reach the size field.
        Window => "IMEM mapping does not reach the size field",
        /// Table or reservation is too small.
        Capacity => "Table or reservation is too small",
        /// No such record.
        Index => "No such record",
        /// Empty, unaligned or overflowing reservation.
        Size => "Empty, unaligned or overflowing reservation",
        /// Unaligned or overflowing physical address.
        Address => "Unaligned or overflowing physical address",
        /// Invalid record name.
        Name => "Invalid record name",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Firmware has not enabled its SMEM minidump service.
        Service => "minidump service unavailable",
        /// Unsupported table format.
        Version(u32) => "unknown table format {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Secure memory provider failed.
        Bridge(hw::Kind) => "bridge operation failed with {:?}",
        /// Firmware table already published.
        Busy => "Firmware table already published",
        /// IMEM publication replaced.
        Changed => "IMEM publication replaced",
        /// IMEM did not retain the published value.
        Readback => "IMEM did not retain the published value",
    }
}
