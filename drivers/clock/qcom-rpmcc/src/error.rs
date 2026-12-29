//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unassigned clock binding.
        Id(u16) => "Clock ID {}",
        /// Unrepresentable clock rate.
        Rate => "Unrepresentable clock rate",
        /// Clock controller needs initialization or recovery.
        State => "Clock controller needs initialization or recovery",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware vote failed.
        Rpm(hw::Kind) => "RPM {:?}",
    }
}
pub(crate) fn bus(e: impl rpm::BusError) -> Error {
    Error::from_bus(e, Fault::Rpm)
}
