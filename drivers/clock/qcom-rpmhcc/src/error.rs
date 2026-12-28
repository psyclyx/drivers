//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unassigned clock binding.
        Id(u16) => "clock ID {}",
        /// Rate on a fixed clock, or one the bus unit cannot express.
        Rate => "unrepresentable clock rate",
        /// The controller needs initialization or recovery.
        State => "clock controller needs initialization or recovery",
    }
    /// Missing resources.
    pub enum Unsupported {
        /// The command database has no address for this clock.
        Absent(crate::Clock) => "{:?} is not in the command database",
    }
    /// Device faults.
    pub enum Fault {
        /// Vote failed.
        Rpmh(hw::Kind) => "RPMh {:?}",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Rpmh(k)),
    }
}
