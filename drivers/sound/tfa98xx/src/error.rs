//! Controller errors and wait labels.
hw::errors! {
    /// What a wait was for.
    pub enum Wait {
        /// The manager to accept register settings.
        Awake => "the manager to leave power-down",
        /// The clock generator to lock to the bit clock.
        Clocks => "a stable bit clock",
        /// The manager to finish powering down.
        PowerDown => "the manager to power down",
        /// The calibration memory to finish a row.
        Memory => "the calibration memory",
    }
    /// Request errors.
    pub enum Invalid {
        /// Amplifier is outside the required state.
        State => "Amplifier is outside the required state",
        /// Invalid client address or timing.
        Config => "Invalid client address or timing",
        /// Container bytes that do not decode.
        Container(crate::container::Malformed) => "Tuning container: {:?}",
        /// The container describes another amplifier.
        Device => "Container device is for another address",
        /// No such profile.
        Profile(u8) => "No profile {} for this amplifier",
        /// No such volume step.
        Step(u8) => "No volume step {}",
        /// Resistance or resonance outside the storable range.
        Calibration => "Calibration value out of range",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Another member of the family, or another part.
        Revision(u16) => "Amplifier revision {:#x}",
        /// The one-time-programmed parts have no calibration memory.
        CalibrationMemory => "No calibration memory",
    }
    /// Device faults.
    pub enum Fault {
        /// I²C adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// GPIO controller failure.
        Gpio => "GPIO controller failure",
        /// The calibration did not read back.
        Readback(u8) => "Readback mismatch at register {:#x}",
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
