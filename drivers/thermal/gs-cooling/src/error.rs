//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Cooling controller is not ready.
        State => "Cooling controller is not ready",
        /// Invalid CPU point or cooling table.
        Table => "Invalid CPU point or cooling table",
        /// Duplicate clock identifier.
        Clocks => "Duplicate clock identifier",
        /// Unsupported cooling state.
        Level => "Unsupported cooling state",
        /// Invalid power coefficient or result.
        Power => "Invalid power coefficient or result",
        /// Invalid CPU count or load.
        Load => "Invalid CPU count or load",
        /// Insufficient frame rate storage.
        Capacity => "Insufficient frame rate storage",
    }
    /// Device faults.
    pub enum Fault {
        /// Invalid ECT power table.
        Table(ect::Error) => "ECT {:?}",
        /// Clock vote failure.
        Bus(hw::Kind) => "Cooling request {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    Error::from_bus(e, Fault::Bus)
}
