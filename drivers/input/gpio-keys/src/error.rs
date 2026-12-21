//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid key controller state.
        State => "Invalid key controller state",
        /// Unknown input.
        Index(usize) => "key index {}",
        /// An interrupt-only source must be a key.
        Action => "An interrupt-only source must be a key",
        /// Each code must be unique and at least one press is required.
        Combination => "Invalid key combination",
        /// Cannot mask a shared interrupt.
        Shared => "Cannot mask a shared interrupt",
    }
    /// Device faults.
    pub enum Fault {
        /// GPIO read failed.
        Pin(hw::Kind) => "input pin {:?}",
    }
}

pub(crate) fn pin(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Pin(k).into(),
    }
}
