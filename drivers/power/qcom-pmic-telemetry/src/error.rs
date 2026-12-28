//! Setup, record and bus failures.
hw::errors! {
    /// Invalid setup or call order.
    pub enum Invalid {
        /// The call does not fit the lifecycle.
        State => "wrong lifecycle state",
        /// Thresholds must fall from cold to hot.
        Thresholds => "thresholds must be strictly falling codes",
        /// The interval must be 100 ms to 25.5 s.
        Interval(u16) => "sample interval {} ms out of range",
        /// A frame count of zero.
        Frames => "zero frames",
        /// Not one of the three sample pages.
        Page(u8) => "no sample page {}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Not the panel supply of PMD802x.
        Subtype(u8) => "panel supply subtype {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI transfer failure.
        Bus(hw::Kind) => "SPMI {:?}",
        /// A field did not take its value.
        Latch(u8) => "register {:#x} failed to latch",
        /// The firmware timer settings are unusable.
        Timer => "unusable telemetry timer",
        /// The record kept restarting while it was read.
        Torn => "telemetry restarted during every read",
        /// A sample position outside its page.
        Position(u8) => "sample position {:#x} out of range",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
