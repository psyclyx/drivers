//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Cooling controller is busy or unavailable.
        State => "Cooling controller is busy or unavailable",
        /// Missing or unusable regulator levels.
        Table => "Missing or unusable regulator levels",
        /// Invalid cooling state.
        Level(u32) => "invalid cooling state {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware or regulator failure.
        Bus(hw::Kind) => "cooling request {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
