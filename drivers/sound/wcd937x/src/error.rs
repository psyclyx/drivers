//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Headset ADC completion.
        Adc => "Headset ADC completion",
        /// Impedance ramp completion.
        Ramp => "Impedance ramp completion",
        /// Impedance result discharge.
        Drain => "Impedance result discharge",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// Conflicting active audio path.
        Busy => "Conflicting active audio path",
        /// Unsupported PCM rate or word size.
        Clock => "Unsupported PCM rate or word size",
        /// Invalid static or playback supply sequence.
        Supply => "Invalid supply sequence",
        /// Gain index outside hardware range.
        Gain => "Gain index outside hardware range",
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
        /// IRQ snapshot predates a reconfiguration or has been consumed.
        Stale => "Stale codec interrupt snapshot",
        /// No unused interrupt sequence number remains.
        Sequence => "Interrupt sequence exhausted",
        /// Invalid impedance measurement parameters.
        Impedance => "Invalid impedance measurement parameters",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported codec variant.
        Variant(u8) => "Unsupported codec variant {}",
        /// Capture path requires WCD9375.
        Capture => "Capture path requires WCD9375",
    }
    /// Device faults.
    pub enum Fault {
        /// SoundWire failure.
        Bus(hw::Kind) => "SoundWire failure {:?}",
        /// An external supply vote failed.
        Supply(hw::Kind) => "External supply failure {:?}",
        /// Reset signal unavailable.
        Gpio => "Reset signal unavailable",
        /// Unexpected chip identity.
        Identity(u32) => "Unexpected chip identity {:#x}",
        /// Headset ADC timed out.
        Adc => "Headset ADC timed out",
        /// Invalid impedance result.
        Ramp => "Invalid impedance result",
        /// A stable analog control did not retain a write.
        Readback(usize) => "Codec readback mismatch at {:#x}",
        /// Headset register restoration failed.
        Restore => "Headset register restoration failed",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const ROUTE: Error = Error::Invalid(Invalid::Route);
pub(crate) fn bus(e: impl soundwire::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
