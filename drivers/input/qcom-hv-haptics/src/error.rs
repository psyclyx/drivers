//! Setup, playback and bus failures.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// HPWR_INTF is ready or off after a voltage change.
        Supply => "haptics supply to settle",
    }
    /// Invalid setup or call order.
    pub enum Invalid {
        /// The call does not fit the lifecycle.
        State => "wrong lifecycle state",
        /// Voltage above the range of the driver stage.
        Voltage(u16) => "drive voltage {} mV out of range",
        /// Resonance period of zero or above 20.475 ms.
        Period(u16) => "resonance period {} us out of range",
        /// FIFO threshold must be a multiple of 64 below 45 percent.
        Threshold(u16) => "FIFO threshold {} out of range",
        /// No samples, or other samples than those that play.
        Samples => "no samples or a different waveform",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Configuration and pattern block revisions.
        Revision(u16, u16) => "haptics revisions {:#x} and {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI or SoundWire transfer failure.
        Bus(hw::Kind) => "bus {:?}",
        /// A field did not take its value.
        Latch(u8) => "register {:#x} failed to latch",
        /// More samples than the FIFO holds.
        Fill(u16) => "FIFO reports {} samples",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
