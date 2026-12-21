//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Watchdog clock, thresholds or service interval out of range.
        Timing => "Watchdog clock, thresholds or service interval out of range",
        /// Watchdog outside the required state.
        State => "Watchdog outside the required state",
    }
    /// Device faults.
    pub enum Fault {
        /// Register did not latch.
        Readback(usize) => "Watchdog readback mismatch at {:#x}",
        /// Watchdog unexpectedly disabled.
        Disabled => "Watchdog unexpectedly disabled",
    }
}
