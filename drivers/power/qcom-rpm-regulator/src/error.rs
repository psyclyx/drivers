//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Regulator controller unavailable.
        State => "Regulator controller unavailable",
        /// A duplicate resource or a rebound slot on a different regulator.
        Rail => "Duplicate or mismatched regulator resource",
        /// Client index outside storage.
        Client => "Client index outside storage",
        /// Unsupported parameter or value.
        Parameter(crate::Key) => "parameter {:?}",
        /// Bad mode threshold or load.
        Load => "Bad mode threshold or load",
        /// Incompatible voltage selector or range.
        Voltage => "Incompatible voltage selector or range",
        /// Unsupported operating mode.
        Mode => "Unsupported operating mode",
        /// Invalid preset table or requested level outside its range.
        Preset => "Invalid regulator preset",
        /// Too many regulator parameters.
        Capacity => "Too many regulator parameters",
    }
    /// Device faults.
    pub enum Fault {
        /// RPM update failed.
        Rpm(hw::Kind) => "RPM {:?}",
    }
}
pub(crate) fn bus(e: impl rpm::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Rpm(k)),
    }
}
