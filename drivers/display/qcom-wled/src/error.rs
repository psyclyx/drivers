//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid pages or current sinks.
        Config => "Invalid pages or current sinks",
        /// Unrepresentable electrical limit.
        Limit => "Unrepresentable electrical limit",
        /// Backlight state.
        State => "Backlight state",
        /// Brightness or current outside configured range.
        Level => "Brightness or current outside configured range",
        /// Invalid or unrepresentable gauge measurement.
        Measurement => "Invalid battery measurement",
        /// Unsupported flash timing.
        Timing => "Unsupported flash timing",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Flash path disabled.
        Flash => "Flash path disabled",
        /// CABC requires the 12-bit path.
        Cabc => "CABC requires the 12-bit path",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI adapter failure.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// No usable backlight strings.
        Strings => "No usable backlight strings",
        /// A static field did not latch. Carries the page-relative offset.
        Latch(u8) => "WLED write ignored at {:#x}",
        /// Converter fault.
        Converter(u8) => "WLED fault {:#x}",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
