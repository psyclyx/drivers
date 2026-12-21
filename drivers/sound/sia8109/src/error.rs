//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Amplifier is outside the required state.
        State => "Amplifier is outside the required state",
        /// Invalid client, OWI pulse width or retry budget.
        Config => "Invalid client, OWI pulse width or retry budget",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unrecognized chip ID.
        Id(u8) => "Unrecognized amplifier ID {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// I²C adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// GPIO controller failure.
        Gpio => "GPIO controller failure",
        /// OWI gap exceeded the device limit.
        Timing => "OWI gap exceeded the device limit",
        /// Readback mismatch.
        Readback(u8) => "Readback mismatch at register {:#x}",
        /// Unrecognized boost code.
        Boost(u8) => "Unknown boost code {:#x}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}

pub(crate) fn gpio(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        _ => Error::Device(Fault::Gpio),
    }
}
