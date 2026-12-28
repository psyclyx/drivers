//! Setup, tuning and bus failures.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// RPTR_OK in the status register.
        Ready => "eUSB2 repeater OK status",
    }
    /// Invalid setup or call order.
    pub enum Invalid {
        /// Not a tuning register, or a value outside its field.
        Tune(u8) => "invalid tune for register {:#x}",
        /// No start has reached the device.
        State => "repeater not started",
    }
    /// Hardware failures.
    pub enum Fault {
        /// SPMI transfer failure.
        Bus(hw::Kind) => "SPMI {:?}",
        /// A field did not take its value.
        Latch(u8) => "register {:#x} failed to latch",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
