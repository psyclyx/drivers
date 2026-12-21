//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Best-effort shutdown after a fault.
        Shutdown => "Fault shutdown",
        /// First ADC conversion.
        Conversion => "First ADC conversion",
        /// Valid SYS_STS.
        Status => "Valid SYS_STS",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation outside the current converter state.
        State => "Operation outside the current converter state",
        /// Inconsistent or unrepresentable protection settings.
        Limits => "Inconsistent or unrepresentable protection settings",
        /// Invalid programmable source envelope.
        Supply => "Invalid programmable source envelope",
        /// Current, voltage or taper target out of range.
        Target => "Current, voltage or taper target out of range",
        /// Requested setting does not match the prepared supply.
        Contract => "Requested setting does not match the prepared supply",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected device ID.
        Id(u8) => "Device ID {:#x}",
        /// Unexpected silicon revision.
        Revision(u8) => "Revision {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// Power path changed or input missing.
        Source => "Power path changed or input missing",
        /// Battery voltage outside operating window.
        Battery => "Battery voltage outside operating window",
        /// Bus voltage outside operating window.
        Voltage => "Bus voltage outside operating window",
        /// Unexpected register value.
        Readback(u8) => "Readback mismatch at {:#x}",
        /// Converter state mismatch.
        Status(u8) => "SYS_STS {:#x}",
        /// Safety or fault status asserted.
        Protection(u32) => "Protection flags {:#010x}",
        /// Source cannot sustain regulation.
        Limit => "Source cannot sustain regulation",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
