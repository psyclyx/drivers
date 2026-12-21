//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Stable nonzero sleep clock.
        Counter => "Stable nonzero sleep clock",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid or short MMIO region.
        Mapping => "Invalid or short MMIO region",
        /// Record index outside the selected format.
        Index(usize) => "invalid record index {}",
        /// Missing sleep clock.
        Rate => "Missing sleep clock",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware record changed during snapshot.
        Changed => "Firmware record changed during snapshot",
    }
}
