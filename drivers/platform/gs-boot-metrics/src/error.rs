//! SRAM reader errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Misaligned or short SRAM mapping.
        Mapping => "Misaligned or short SRAM mapping",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Maximum exceeds the firmware format.
        Maximum(u32) => "unsupported boot metrics capacity {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware changed during the snapshot.
        Changed => "Firmware changed during the snapshot",
    }
}
