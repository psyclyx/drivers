//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Regulator startup.
        Ready(u8) => "LDO{} ready",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid slave IDs, limits or timing.
        Config => "Invalid slave IDs, limits or timing",
        /// No allowed voltage in the requested interval.
        Voltage => "No allowed voltage in the requested interval",
        /// Controller outside the required state.
        State => "Controller outside the required state",
        /// Output configuration requires a disabled rail.
        Live => "Output configuration requires a disabled rail",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected QPNP type or subtype.
        Part(u8,u8) => "Unexpected REVID type {:#x} subtype {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Bus(hw::Kind) => "QPNP error {:?}",
        /// Overcurrent detected.
        Current(u8) => "LDO{} overcurrent",
        /// A static register field did not latch.
        Field(u16) => "PM8008 register {:#x} mismatch",
        /// Voltage readback mismatch.
        Readback(u8) => "LDO{} VSET mismatch",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
