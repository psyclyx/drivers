//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid zone geometry or mapping length.
        Mapping => "Invalid zone geometry or mapping length",
        /// Requested section is absent or out of range.
        Zone => "Requested section is absent or out of range",
        /// Read begins outside stored data.
        Range => "Read begins outside stored data",
        /// Zone has not been started.
        State => "Zone has not been started",
        /// Invalid timestamp or crash header.
        Time => "Invalid timestamp or crash header",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// A split would misalign a retained header.
        Alignment => "A split would misalign a retained header",
        /// Zone exceeds the signed Linux counters.
        Capacity => "Zone exceeds the signed Linux counters",
    }
    /// Device faults.
    pub enum Fault {
        /// Uninitialized zone or incompatible trace version.
        Signature => "Uninitialized zone or incompatible trace version",
        /// Damaged retained cursor or length.
        Header => "Damaged retained cursor or length",
        /// Retained header changed during access.
        Changed => "Retained header changed during access",
        /// Retained header did not accept the write.
        Commit => "Retained header did not accept the write",
    }
}
