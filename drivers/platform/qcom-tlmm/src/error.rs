//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Pin outside the GPIO range.
        Pin(u8) => "TLMM pin {}",
        /// Unsupported drive in mA.
        Drive(u8) => "drive {} mA",
        /// GPIO is not an output.
        State => "GPIO is not an output",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Mux function absent on pin.
        Function => "Mux function absent on pin",
        /// Reserved by firmware.
        Reserved(u8) => "reserved GPIO {}",
        /// Pin has no TLMM wake gate.
        Wake => "Pin has no TLMM wake gate",
        /// No independent drive setting on this pad.
        Drive => "No independent drive setting on this pad",
    }
    /// Hardware readback failures.
    pub enum Fault {
        /// Output latch, mux or storage setting did not latch.
        Readback(usize) => "TLMM readback mismatch at {:#x}",
        /// IRQ delivery or routing fields did not latch.
        Interrupt(u8) => "IRQ configuration readback mismatch on GPIO {}",
        /// The requested wake state did not latch.
        Wake(u8) => "wake readback mismatch on GPIO {}",
    }
}
