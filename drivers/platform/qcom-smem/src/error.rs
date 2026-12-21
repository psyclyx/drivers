//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// TCSR hardware mutex.
        Mutex => "TCSR hardware mutex",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid host, lock or timing parameters.
        Config => "Invalid host, lock or timing parameters",
        /// SMEM mapping size or alignment.
        Memory => "SMEM mapping size or alignment",
        /// Inactive SMEM controller.
        State => "Inactive SMEM controller",
        /// SMEM item ID.
        Item => "SMEM item ID",
        /// Zero or unrepresentable item size.
        Size => "Zero or unrepresentable item size",
        /// SMEM item already allocated.
        Exists => "SMEM item already allocated",
        /// Partition out of memory.
        Space => "Partition out of memory",
        /// Remote host out of range.
        Host => "Remote host out of range",
        /// Item outside mapping.
        Mapping => "Item outside mapping",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported SBL major version.
        Version(u16) => "SMEM version {}",
        /// Unsupported partition table format.
        Table(u32) => "SMEM table version {}",
        /// Item in unmapped auxiliary memory.
        Auxiliary(u32) => "SMEM auxiliary base {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Uninitialized or corrupt firmware header.
        Uninitialized => "Uninitialized or corrupt firmware header",
        /// Unexpected hardware lock owner.
        Ownership(u32) => "SMEM mutex owner {:#x}",
        /// Missing, overlapping or malformed partitions.
        Directory => "Missing, overlapping or malformed partitions",
        /// Invalid partition header or free offsets.
        Partition => "Invalid partition header or free offsets",
        /// Malformed item metadata.
        Entry => "Malformed item metadata",
        /// Invalid item canary.
        Canary => "Invalid item canary",
        /// Existing allocation has unexpected length.
        Size => "Existing allocation has unexpected length",
    }
}
