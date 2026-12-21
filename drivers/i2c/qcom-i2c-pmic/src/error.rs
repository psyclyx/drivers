//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Missing, reserved or duplicate address.
        Address => "Missing, reserved or duplicate address",
        /// Empty transfer, more than eight bytes or page crossing.
        Span => "Empty transfer, more than eight bytes or page crossing",
        /// Missing, oversized or duplicate interrupt domain.
        Domain => "Missing, oversized or duplicate interrupt domain",
        /// Unknown page or line.
        Source => "Unknown page or line",
        /// Interrupt domain outside the required state.
        State => "Interrupt domain outside the required state",
    }
    /// Device faults.
    pub enum Fault {
        /// The requested PMIC interrupt settings did not latch.
        IrqConfig => "Interrupt configuration did not latch",
        /// Transport failure.
        Bus(i2c::ErrorKind) => "I²C error {:?}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
