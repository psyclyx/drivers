//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// DMA CRC completion.
        Crc => "DMA CRC completion",
        /// P5.x ready.
        Boot => "P5.x ready",
    }
    /// Request errors.
    pub enum Invalid {
        /// Zero width or height.
        Size => "empty panel",
        /// Invalid ILI container.
        Image => "Invalid ILI container",
        /// Operation outside active mode.
        State => "Operation outside active mode",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown silicon ID.
        Chip(u32) => "ILI7807 PID {:#x}",
        /// Unsupported firmware layout.
        Version => "Unsupported firmware layout",
    }
    /// Device faults.
    pub enum Fault {
        /// SPI adapter error.
        Bus(hw::error::Kind) => "SPI {:?}",
        /// Slave handshake.
        Ack(u8) => "SPI acknowledgement {:#x}",
        /// Hardware CRC mismatch.
        Crc => "Hardware CRC mismatch",
        /// Bad P5.x packet or checksum.
        Packet => "Bad P5.x packet or checksum",
    }
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
