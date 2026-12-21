//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// Contact or wake hold is active.
        Busy => "Contact or wake hold is active",
        /// Touch slot is out of range.
        Slot => "Touch slot is out of range",
        /// Invalid touch region.
        Area => "Invalid touch region",
        /// Invalid coordinate width.
        Width => "Invalid coordinate width",
        /// Coordinate exceeds supported range.
        Coordinate => "Coordinate exceeds supported range",
        /// Invalid event or configuration.
        Packet => "Invalid event or configuration",
        /// Insufficient event storage.
        Storage => "Insufficient event storage",
        /// Invalid or unbalanced wake hold.
        Hold => "Invalid or unbalanced wake hold",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// No direct detector input.
        Detector => "No direct detector input",
        /// Unknown touch configuration version.
        Version(u32) => "Touch version {}",
    }
    /// Device faults.
    pub enum Fault {
        /// GPIO transfer failed.
        Gpio(hw::Kind) => "GPIO error {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const PACKET: Error = Error::Invalid(Invalid::Packet);
pub(crate) fn gpio(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Gpio(k)),
    }
}
