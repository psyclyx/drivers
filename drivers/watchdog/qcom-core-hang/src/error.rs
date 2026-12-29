//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unexpected state.
        State => "Unexpected state",
        /// Missing CPU resource.
        Cpu => "Missing CPU resource",
        /// Missing, aliased or unaligned stall monitor address.
        Address => "Missing, aliased or unaligned stall monitor address",
        /// PMU selector does not fit its register field.
        Event => "PMU selector does not fit its register field",
        /// Zero stall threshold.
        Threshold => "Zero stall threshold",
        /// No monitor fields requested.
        Empty => "No monitor fields requested",
    }
    /// Device faults.
    pub enum Fault {
        /// Secure I/O error.
        Bus(hw::Kind) => "secure access {:?}",
        /// Register did not accept a write.
        Readback(usize) => "stall monitor on CPU {} rejected a write",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    Error::from_bus(e, Fault::Bus)
}
