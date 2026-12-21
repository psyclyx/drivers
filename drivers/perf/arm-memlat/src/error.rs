//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid event pair, interval or filter.
        Config => "Invalid event pair, interval or filter",
        /// Invalid monitor state.
        State => "Invalid monitor state",
        /// Missing performance counter for latency measurement.
        Events => "Missing performance counter for latency measurement",
        /// Invalid frequency table or ordering.
        Table => "Invalid frequency table or ordering",
        /// Non-monotonic measurement time.
        Timestamp => "Non-monotonic measurement time",
        /// Invalid idle depth.
        Depth => "Invalid idle depth",
        /// Overlapping or incorrectly scaled domain.
        Output => "Overlapping or incorrectly scaled domain",
        /// Previous output change requires recovery.
        Pending => "Previous output change requires recovery",
    }
    /// Device faults.
    pub enum Fault {
        /// Performance monitor error.
        Counter(hw::Kind) => "counter provider {:?}",
        /// Clock provider error.
        Clock(hw::Kind) => "clock provider {:?}",
        /// Interconnect provider error.
        Path(hw::Kind) => "interconnect provider {:?}",
    }
}
use hw::error::BusError;
fn map(e: impl BusError, wrap: fn(hw::Kind) -> Fault) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(wrap(k)),
    }
}
pub(crate) fn counter(e: impl BusError) -> Error {
    map(e, Fault::Counter)
}
pub(crate) fn clock(e: impl BusError) -> Error {
    map(e, Fault::Clock)
}
pub(crate) fn path(e: impl BusError) -> Error {
    map(e, Fault::Path)
}
