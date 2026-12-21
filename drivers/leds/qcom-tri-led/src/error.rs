//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid sink mapping, PWM period or PBS page.
        Config => "Invalid sink mapping, PWM period or PBS page",
        /// LED controller needs start or recovery.
        State => "LED controller needs start or recovery",
        /// Missing source.
        Source(u8) => "Unassigned LED source {}",
        /// Invalid PWM period or pattern.
        Waveform => "Invalid PWM period or pattern",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected peripheral.
        Type(u8) => "Unexpected LED type {:#x}",
        /// PBS vote requires LED2H0L12.
        Pbs => "PBS vote requires LED2H0L12",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI failure.
        Bus(hw::Kind) => "SPMI error {:?}",
        /// Waveform programming failure.
        Provider(hw::Kind) => "PWM error {:?}",
        /// LED enable did not latch.
        Readback => "LED enable did not latch",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
pub(crate) fn pwm(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Provider(k)),
    }
}
