//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid limiter state.
        State => "Invalid limiter state",
        /// Incompatible divider options.
        Profile => "Incompatible divider options",
        /// Zero ceiling or invalid ramp.
        Rate => "Zero ceiling or invalid ramp",
        /// Duplicate or missing domain.
        Domain => "Duplicate or missing domain",
        /// Invalid warning interval.
        Timeouts => "Invalid warning interval",
        /// Invalid meter channel.
        Channel => "Invalid meter channel",
        /// Invalid trip level.
        Level => "Invalid trip level",
    }
    /// Device faults.
    pub enum Fault {
        /// Divider readback mismatch.
        Latch(usize) => "Divider readback mismatch at {:#x}",
        /// System register failure.
        Pmu(hw::Kind) => "System register failure {:?}",
        /// Clock ceiling failed.
        Clock(hw::Kind) => "Clock ceiling failed {:?}",
    }
}

pub(crate) fn system(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Pmu(k)),
    }
}
pub(crate) fn clock(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Clock(k)),
    }
}
