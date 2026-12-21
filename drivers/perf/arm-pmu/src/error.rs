//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Counter bank transition out of order.
        State => "Counter bank transition out of order",
        /// Invalid counter capacity or sampling limits.
        Config => "Invalid counter capacity or sampling limits",
        /// No available counter.
        Full => "No available counter",
        /// Expired counter handle.
        Stale => "Expired counter handle",
        /// CHAIN selector or reserved event configuration.
        Reserved => "CHAIN selector or reserved event configuration",
        /// Invalid sampling period.
        Period => "Invalid sampling period",
        /// Event threshold exceeds hardware field.
        Threshold => "Event threshold exceeds hardware field",
        /// Activity counter unavailable.
        Activity => "Activity counter unavailable",
        /// Invalid software increment.
        Increment => "Invalid software increment",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported PMU version.
        Version(u8) => "PMU version {}",
        /// Filters, chaining or sampling unavailable on this bank.
        Event => "Filters, chaining or sampling unavailable on this bank",
        /// Cluster has no event counters.
        Missing => "Cluster has no event counters",
    }
    /// Device faults.
    pub enum Fault {
        /// System register transport.
        Access(hw::Kind) => "system register access {:?}",
        /// Counter pair could not be sampled consistently.
        Unstable => "Counter pair could not be sampled consistently",
        /// Counter topology changed across power loss.
        Changed => "Counter topology changed across power loss",
        /// No more unique handles.
        Overflow => "No more unique handles",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Access(k)),
    }
}
