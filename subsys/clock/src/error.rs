//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Restore outstanding clock first.
        Pending => "Restore outstanding clock first",
        /// No free clock request slot.
        Capacity => "No free clock request slot",
        /// A clock pair needs two independent outputs.
        Pair => "duplicate clock pair identifier",
        /// Zero clock rate.
        Rate => "Zero clock rate",
    }
    /// Device faults.
    pub enum Fault {
        /// Provider failed.
        Provider(hw::Kind) => "Clock provider {:?}",
    }
}
pub(crate) fn map(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Provider(k)),
    }
}
