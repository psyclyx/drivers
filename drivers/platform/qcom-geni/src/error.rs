//! Failure vocabulary shared by all three protocols.
hw::errors! {
    /// Bounded waits.
    pub enum Wait {
        /// Bus transfer.
        Command => "GENI command completion",
        /// Sequencer cancellation.
        Cancel => "command cancellation",
        /// Forced abort.
        Abort => "command abort",
        /// Built-in DMA state-machine reset.
        DmaReset => "DMA reset completion",
        /// Last character.
        Drain => "UART transmitter to idle",
        /// A character with an error, or a break. Reception goes on.
        Line => "UART line",
    }
    /// Caller errors.
    pub enum Invalid {
        /// Wrong API for this engine or not started.
        State => "engine state or protocol",
        /// Unusable source clock or output frequency.
        Clock => "clock divider or source",
        /// Invalid size.
        Length => "message length",
        /// Payload mapping overlaps another mapping or overflows.
        Mapping => "DMA mapping",
        /// Drain completed input before quiescing the high-speed port.
        Pending => "unread UART data",
        /// Invalid CS.
        Select => "SPI chip select",
    }
    /// Hardware limitations.
    pub enum Unsupported {
        /// The I²C hub has neither DMA nor another protocol.
        Hub => "operation on an I2C hub engine",
        /// The loaded protocol has no matching DMA bus adapter.
        Dma => "DMA protocol",
        /// An external GPIO cannot precede a firmware-owned bus lock.
        External => "external GPIO selection on GPI",
        /// Protocol mismatch.
        Firmware(u8) => "loaded firmware protocol {}",
        /// No FIFO interface.
        Gsi => "GSI-only engine",
        /// FIFO dimensions.
        Geometry => "FIFO geometry",
        /// Protocol mangling and ten-bit addresses.
        Message => "I2C flags or address",
    }
    /// Hardware faults.
    pub enum Fault {
        /// I²C address or data NACK.
        Nak => "I2C NACK",
        /// Lost arbitration.
        Arbitration => "arbitration lost",
        /// I²C line protocol violation.
        Bus => "bus protocol",
        /// A target holds SDA or SCL low, so the engine cannot stop. Free
        /// the target and stop again.
        Lines => "I2C lines held low",
        /// SPI clock polarity did not latch while the target was idle.
        Polarity(u32) => "SPI polarity {:#x}",
        /// Main sequencer error.
        Command(u32) => "main IRQ status {:#x}",
        /// UART secondary sequencer parity, framing, break or FIFO error.
        Line(u32) => "UART secondary IRQ status {:#x}",
        /// External channel failure.
        Provider(hw::Kind) => "GPI provider {:?}",
        /// Built-in DMA invalid completion or bus error.
        Dma(u32) => "DMA status {:#x}",
        /// Surplus or missing data.
        Count => "payload and transfer length disagree",
    }
}
impl i2c::FaultKind for Fault {
    fn bus_kind(&self) -> i2c::ErrorKind {
        match self {
            Self::Nak => i2c::ErrorKind::NoAck,
            Self::Arbitration => i2c::ErrorKind::ArbitrationLost,
            Self::Bus | Self::Lines => i2c::ErrorKind::Protocol,
            Self::Command(_)
            | Self::Polarity(_)
            | Self::Dma(_)
            | Self::Provider(_)
            | Self::Count
            | Self::Line(_) => i2c::ErrorKind::Io,
        }
    }
}
