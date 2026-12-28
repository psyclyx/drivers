//! Controller errors and wait labels.
hw::errors! {
    /// Bounded operation.
    pub enum Wait {
        /// Headset conversion.
        Adc => "headset conversion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// Conflicting active audio path.
        Busy => "Conflicting active audio path",
        /// Gain index outside hardware range.
        Gain => "Gain index outside hardware range",
        /// Crosstalk scale outside hardware range.
        Crosstalk => "Crosstalk scale outside hardware range",
        /// Microphone voltage outside hardware range.
        Bias => "Microphone voltage outside hardware range",
        /// Missing or conflicting channel assignment.
        Route => "Missing or conflicting channel assignment",
        /// Invalid amplifier combination.
        Outputs => "Invalid amplifier combination",
        /// Invalid capture channels.
        Inputs => "Invalid capture channels",
        /// Invalid headset thresholds or debounce.
        Threshold => "Invalid headset thresholds or debounce",
        /// Unknown interrupt bits.
        Irq => "Unknown interrupt bits",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Silicon revision byte without a known register layout.
        Revision(u8) => "Unsupported codec revision {}",
    }
    /// Device faults.
    pub enum Fault {
        /// SoundWire failure.
        Bus(hw::Kind) => "SoundWire failure {:?}",
        /// Reset signal unavailable.
        Gpio => "Reset signal unavailable",
        /// Unexpected chip identity.
        Identity(u32) => "Unexpected chip identity {:#x}",
        /// The headset converter gave up.
        Adc => "Headset converter timed out",
        /// Headset register restoration failed.
        Restore => "Headset register restoration failed",
        /// A stable analog control did not retain a write.
        Readback(usize) => "Codec readback mismatch at {:#x}",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const ROUTE: Error = Error::Invalid(Invalid::Route);
pub(crate) const INPUTS: Error = Error::Invalid(Invalid::Inputs);
pub(crate) const GAIN: Error = Error::Invalid(Invalid::Gain);
pub(crate) fn bus(e: impl soundwire::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
