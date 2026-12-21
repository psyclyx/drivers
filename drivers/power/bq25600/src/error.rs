//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unrepresentable charge profile.
        Profile => "Unrepresentable charge profile",
        /// Charger is outside the required state.
        State => "Charger is outside the required state",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown charger.
        Part(u8) => "Unsupported part {:#x}",
        /// Controller already in boost mode.
        Boost => "Controller already in boost mode",
    }
    /// Device faults.
    pub enum Fault {
        /// Charge enable pin failure.
        Gpio(hw::Kind)=>"CE control ({:?})",
        /// The charge enable pad did not reach the requested level.
        Enable=>"CE readback",
        /// Input lost, thermally limited or above the protection window.
        Supply=>"parallel supply",
        /// I²C adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// Profile readback mismatch.
        Mismatch(u8) => "Readback mismatch at register {:#x}",
        /// Charger fault detected.
        Latched(u8) => "Charger fault {:#x}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
