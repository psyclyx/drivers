//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Bank unavailable.
        State => "Bank unavailable",
        /// Not enough record slots.
        Capacity => "Not enough record slots",
        /// Unowned record bank.
        Source => "Unowned record bank",
        /// Missing or duplicate interrupt.
        Line => "Missing or duplicate interrupt",
        /// Invalid or offline CPU for this error.
        Affinity => "Invalid or offline CPU for this error",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unrecognized processor.
        Part(u16) => "unknown CPU part {:#x}",
        /// Missing RAS records.
        Records(u16) => "insufficient error records {}",
    }
    /// Device faults.
    pub enum Fault {
        /// System register access failed.
        Access(hw::Kind) => "RAS access {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Access(k)),
    }
}
