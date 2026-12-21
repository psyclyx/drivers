//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// External charge-pump permission.
        Permission => "External charge pump enable",
        /// Enabled charge pumps to be switching.
        Switching => "Enabled charge pumps to be switching",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid PMIC IDs, current range or timing.
        Config => "Invalid PMIC IDs, current range or timing",
        /// Incompatible lifecycle state.
        State => "Incompatible lifecycle state",
        /// Required supply or enable is absent.
        Source => "Required supply or enable is absent",
        /// Secondary converter is absent or disabled.
        Secondary => "Secondary converter is absent or disabled",
        /// Invalid input current setting.
        Current => "Invalid input current setting",
        /// ADC result outside the supported interval.
        Sample => "ADC result outside the supported interval",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Invalid revision byte.
        Revision(u8) => "Unknown revision {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Register I/O failed.
        Bus(hw::Kind) => "QPNP error {:?}",
        /// ADC sampling failed.
        Adc(hw::Kind) => "ADC error {:?}",
        /// Current limit or switch readback mismatch.
        Readback(u8) => "Readback mismatch on slave {}",
        /// Latched protection condition.
        Protection(u8) => "Protection status {:#x}",
        /// Switcher-off fault latch.
        Latch(u8) => "Switch-off latch {:#x}",
        /// Temperature above valid reading range.
        Thermal(i32) => "TEMP out of range at {} m°C",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
