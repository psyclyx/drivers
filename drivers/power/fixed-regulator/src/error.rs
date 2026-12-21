//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Fixed regulator is not acquired.
        State => "Fixed regulator is not acquired",
        /// Invalid fixed supply voltage.
        Voltage => "Invalid fixed supply voltage",
        /// Invalid binary level.
        Level(u16) => "invalid switch level {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Gate transition failed.
        Gate(hw::Kind) => "gate provider {:?}",
    }
}

pub(crate) fn gate(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::Gate(kind).into(),
    }
}
