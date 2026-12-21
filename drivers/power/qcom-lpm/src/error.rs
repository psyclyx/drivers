//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid or overlapping CPU groups.
        Topology => "Invalid or overlapping CPU groups",
        /// Invalid mode fields or idle-level tables.
        Levels => "Invalid mode fields or idle-level tables",
        /// Idle transition out of order.
        State => "Idle transition out of order",
        /// Offline, duplicate or unexpected CPU.
        Cpu(usize) => "invalid CPU {}",
        /// Timer owned or system transport unavailable.
        Busy => "Timer owned or system transport unavailable",
        /// Pending IPI, reschedule request or expired sleep budget.
        Pending => "Pending IPI, reschedule request or expired sleep budget",
        /// Unexpected or missing PSCI resume vector.
        Entry => "Unexpected or missing PSCI resume vector",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// PSCI extended suspend format unavailable.
        Format => "PSCI extended suspend format unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// Control or threshold write did not take effect in this timer bank.
        Timer(usize) => "RIMPS timer {} rejected a write",
        /// PSCI, RPM or wake controller failure.
        Bus(hw::Kind) => "sleep transport error {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
