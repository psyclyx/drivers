//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Clock mux or divider update.
        Update => "Clock mux or divider update",
    }
    /// Request errors.
    pub enum Invalid {
        /// Unknown binding.
        Clock(u16) => "Clock {}",
        /// Ambiguous binding.
        Alias(u16) => "Multiple clocks use {}",
        /// Wrong lifecycle state.
        State => "Wrong lifecycle state",
        /// Duplicate bank, short mapping or zero input clock.
        Config => "Duplicate bank, short mapping or zero input clock",
        /// A rate must be positive.
        Rate => "A rate must be positive",
        /// Clock still held.
        Active => "Clock still held",
        /// Invalid selector.
        Parent => "Invalid selector",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Required CMU is unmapped.
        Unit(crate::Cmu) => "No mapping for {:?}",
        /// Unattainable rate.
        Rate => "Unattainable rate",
        /// Clock does not expose this control.
        Control => "Clock does not expose this control",
        /// System controller unavailable.
        Pad => "System controller unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// Invalid PLL parameters or stopped source.
        Pll => "Invalid PLL parameters or stopped source",
        /// Concurrent clock update.
        Busy => "Concurrent clock update",
        /// Clock setting did not latch.
        Verify => "Clock setting did not latch",
        /// PMU register access failed.
        System(hw::Kind) => "PMU access {:?}",
    }
}
pub(crate) fn system(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Unsupported => Unsupported::Pad.into(),
        hw::Kind::Gone => Error::Gone,
        k => Fault::System(k).into(),
    }
}
