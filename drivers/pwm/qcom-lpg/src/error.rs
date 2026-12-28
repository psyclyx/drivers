//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid channel count, sync mask or page alias.
        Config => "Invalid channel count, sync mask or page alias",
        /// LPG controller needs start or recovery.
        State => "LPG controller needs start or recovery",
        /// Unknown channel.
        Channel(u8) => "Unknown PWM channel {}",
        /// Invalid period, duty or envelope.
        Signal => "Invalid period, duty or envelope",
        /// Pattern exceeds the LUT.
        Space => "Pattern exceeds the LUT",
        /// Incompatible live table entry.
        Conflict(u8) => "Live LUT entry {} differs",
        /// Live patterns share one step duration.
        Pace => "Live patterns share one step duration",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// No hardware LUT for this channel.
        Pattern => "No hardware LUT for this channel",
        /// The pattern firmware has no reverse, alternate or other carrier.
        Firmware => "Pattern firmware has no reverse, alternate or other carrier",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Bus(hw::Kind) => "SPMI error {:?}",
        /// Control did not latch.
        Readback(u8) => "Readback mismatch at offset {:#x}",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
