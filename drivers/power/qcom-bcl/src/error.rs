//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Monitor not available.
        State => "Monitor not available",
        /// Invalid ADC range cell.
        Range => "Invalid ADC range cell",
        /// Current outside comparator range.
        Current(u32) => "invalid current {} mA",
        /// Current trips are not ordered.
        Order => "Current trips are not ordered",
        /// Capacity or depletion outside the percentage range.
        Percent(u8) => "invalid percentage {}",
        /// Invalid level bitmap.
        Irq => "Invalid level bitmap",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI transaction failure.
        Bus(hw::Kind) => "SPMI {:?}",
        /// Monitor control did not latch.
        Enable(u8) => "enable {:#x}",
        /// Threshold pair did not latch.
        Threshold => "Threshold pair did not latch",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
