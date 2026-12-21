//! Faults and request validation.
hw::errors! {
    /// Wait labels.
    pub enum Wait{
        /// Completion of both DMA channels.
        Dma=>"SPI DMA channels",
        /// Last transmit word left the shifter.
        TxDone=>"SPI trailing clocks",
        /// FIFO packet.
        Spi=>"SPI packet",
        /// Data and TRANSFER_DONE.
        I2c=>"I2C message",
        /// STOP completed.
        Idle=>"I2C master idle",
        /// Transmitter empty.
        Drain=>"UART drain",
    }
    /// Request error.
    pub enum Invalid{
        /// Invalid or overlapping DMA storage or peripheral mapping.
        Mapping=>"DMA mapping",
        /// Incompatible API or controller stopped.
        State=>"USI state or mode",
        /// Length outside hardware limits.
        Length=>"transfer length",
        /// Invalid parent or divider.
        Clock=>"clock frequency",
        /// Unaligned register or invalid delay.
        Field=>"USI property",
    }
    /// Controller feature mismatch.
    pub enum Unsupported{
        /// An I²C mode outside the seven-bit subset.
        Message=>"I2C message type",
        /// Only the wired chip select is available.
        Select=>"SPI chip select",
    }
    /// Peripheral or engine faults.
    pub enum Fault{
        /// External controller failure.
        Dma(hw::Kind)=>"DMA channel error {:?}",
        /// HSI2C_INT_NODEV or HSI2C_INT_NO_DEV_ACK.
        Nak=>"I2C NACK",
        /// Error state in HSI2C_INT_STATUS.
        Transfer(u32)=>"I2C transfer error {:#x}",
        /// Overrun or underrun.
        Fifo(u32)=>"FIFO error {:#x}",
        /// Error bits associated with a UART character.
        Line(u8)=>"UART line error {:#x}",
        /// Manual chip select did not latch.
        Select=>"SPI chip select readback",
    }
}
impl i2c::FaultKind for Fault {
    fn bus_kind(&self) -> i2c::ErrorKind {
        match self {
            Self::Nak => i2c::ErrorKind::NoAck,
            Self::Transfer(s) if s & 0x100 != 0 => i2c::ErrorKind::ArbitrationLost,
            Self::Dma(_) | Self::Fifo(_) | Self::Transfer(_) | Self::Line(_) | Self::Select => {
                i2c::ErrorKind::Io
            }
        }
    }
}
