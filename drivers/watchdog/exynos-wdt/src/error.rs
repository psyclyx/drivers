//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Watchdog outside the required state.
        State => "Watchdog outside the required state",
        /// Unrepresentable clock or timeout.
        Timing => "Unrepresentable clock or timeout",
        /// Pretimeout must precede the primary timeout.
        Ratio => "Pretimeout must precede the primary timeout",
        /// CPU outside the configured heartbeat set.
        Cpu => "CPU outside the configured heartbeat set",
        /// Cluster lacks a mapped watchdog.
        Cluster => "Cluster lacks a mapped watchdog",
    }
    /// Device faults.
    pub enum Fault {
        /// Watchdog register failed to latch.
        Readback(usize) => "Readback mismatch at {:#x}",
        /// Watchdog stopped unexpectedly.
        Disabled => "Watchdog stopped unexpectedly",
        /// PMU request failed.
        Pmu(hw::Kind) => "PMU error {:?}",
    }
}
pub(crate) fn pmu(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Pmu(k)),
    }
}
