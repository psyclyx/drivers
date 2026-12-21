//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Bias outputs in regulation.
        Ready => "Bias outputs in regulation",
    }
    /// Request errors.
    pub enum Invalid {
        /// LCDB outside the required state.
        State => "LCDB outside the required state",
        /// Unrepresentable bias voltage or boost headroom.
        Voltage => "Unrepresentable bias voltage or boost headroom",
        /// Different voltage magnitudes in symmetric mode.
        Symmetry => "Different voltage magnitudes in symmetric mode",
        /// Only disabled and configured bias are representable.
        Level(u16) => "Unknown coupled supply level {}",
        /// Invalid sequence or current limit.
        Profile => "Invalid sequence or current limit",
        /// Invalid timing or retry budget.
        Timing => "Invalid timing or retry budget",
        /// Short-circuit protection lockout.
        Lockout => "Short-circuit protection lockout",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Bus(hw::Kind) => "SPMI error {:?}",
        /// Control field did not latch.
        Readback(u8) => "Readback mismatch at offset {:#x}",
        /// Short circuit during startup.
        Short => "Short circuit during startup",
        /// A hardware enable is already armed.
        External => "A hardware enable is already armed",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
