//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid protected register span or unaligned access.
        Resource => "Invalid protected register access",
        /// Register outside the aligned PMU_ALIVE window.
        Offset(usize) => "PMU offset {:#x}",
        /// CPU index or offset outside the map.
        Cpu(u8) => "CPU {}",
        /// Watchdog cluster outside the register map.
        Watchdog(u8) => "Watchdog cluster {}",
        /// External wake line outside the bitmap.
        Wake(u8) => "EINT {}",
        /// Release without acquire or vote count overflow.
        Vote => "Release without acquire or vote count overflow",
    }
    /// Device faults.
    pub enum Fault {
        /// SMC transport failed.
        Transport(hw::Kind) => "SMCCC transport {:?}",
        /// Boot mode did not latch after a successful write.
        Boot(u32) => "boot word {:#x} did not latch",
        /// Gate or wake word did not retain an acknowledged monitor write.
        Readback(usize) => "PMU register {:#x} did not latch",
        /// The watchdog route did not latch.
        Routing(u8) => "Watchdog route {} did not latch",
        /// Monitor rejected the operation.
        Firmware(i32) => "EL3 status {}",
    }
}
