//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Controller offline or transition invalid.
        State => "Controller offline or transition invalid",
        /// Invalid pad or slew layout.
        Layout => "Invalid pad or slew layout",
        /// Unknown pin.
        Pin(u8) => "unknown pin {}",
        /// Pin appears twice in the same operation.
        Duplicate => "Pin appears twice in the same operation",
        /// Invalid current in mA.
        Drive(u8) => "invalid drive {} mA",
        /// Slew must be in 0 through 3.
        Slew(u8) => "invalid slew {}",
        /// GPIO output not enabled.
        Output => "GPIO output not enabled",
        /// Client slots are bitmap positions 0 through 31.
        Client(u8) => "invalid codec pinctrl client {}",
        /// A peer owns incompatible settings.
        Conflict => "conflicting codec pinctrl request",
        /// Invalid wake gate at this index.
        Wake(u8) => "invalid wake gate {}",
        /// Snapshot belongs to a different pad.
        Snapshot => "Snapshot belongs to a different pad",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Function unavailable on this pad.
        Function(u8) => "unavailable selector {}",
        /// No alternative active profile.
        Alternate => "alternate state unavailable",
        /// No hardware wake route at this index.
        Wake(u8) => "unsupported wake gate {}",
        /// No slew register for this pad.
        Slew => "No slew register for this pad",
    }
    /// Device faults.
    pub enum Fault {
        /// Wake gate access or readback failed at this index.
        Wake(u8) => "wake gate fault at index {}",
        /// Configuration failed readback.
        Readback(u8) => "readback mismatch on pin {}",
    }
}
pub(crate) const LAYOUT: Error = Error::Invalid(Invalid::Layout);
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
