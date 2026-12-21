//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// All LED currents settled.
        Ramp => "All LED currents settled",
    }
    /// Request errors.
    pub enum Invalid {
        /// Flash converter outside the requested state.
        State => "Flash converter outside the requested state",
        /// Missing channel or invalid channel mask.
        Channel => "Missing channel or invalid channel mask",
        /// Incompatible group or trigger routing.
        Pair => "Incompatible group or trigger routing",
        /// Current outside channel limits.
        Current => "Current outside channel limits",
        /// Unrepresentable flash safety interval.
        Duration => "Unrepresentable flash safety interval",
        /// Invalid converter parameters.
        Settings => "Invalid converter parameters",
        /// Missing battery impedance.
        Battery => "Missing battery impedance",
        /// Requested current exceeds available µA.
        Budget(u32) => "LED current exceeds {} µA",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected peripheral type.
        Type(u8) => "Unexpected flash peripheral {:#x}",
        /// Incompatible flash layout.
        Subtype(u8) => "Incompatible flash subtype {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Bus(hw::Kind) => "SPMI error {:?}",
        /// Field did not latch.
        Readback(u8) => "Readback mismatch at {:#x}",
        /// Regulator fault.
        Power(u8) => "Regulator status {:#x}",
        /// LED fault.
        Source(u8) => "LED status {:#x}",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
