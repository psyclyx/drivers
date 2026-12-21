//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Command response.
        Response => "Command response",
        /// Bootloader ready to accept application programming.
        Boot=>"Bootloader ready",
        /// One-shot sensor measurements.
        Sensor=>"Sensor report",
        /// Attention after volatile program transfer.
        Download=>"Firmware attention",
        /// Request for host-supplied configuration.
        Configuration=>"Firmware configuration status",
        /// Application ready.
        Application => "Application ready",
    }
    /// Request errors.
    pub enum Invalid {
        /// Scratch space too small.
        Buffer => "Scratch space too small",
        /// Invalid controller state.
        State => "Invalid controller state",
        /// Invalid firmware image, area descriptor or configuration header.
        Image=>"Malformed image",
        /// The checksum of a firmware area failed.
        Checksum=>"Bad image checksum",
        /// Firmware identity or permitted flash ranges do not match the request.
        Target=>"Image target mismatch",
        /// Invalid or overlapping flash windows.
        Window=>"Invalid flash range",
        /// Invalid sensor matrix size.
        Output => "Invalid sensor matrix size",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Application firmware unavailable.
        Mode(u8) => "firmware mode {:#x}",
        /// Unsupported application or packet dimensions.
        Geometry => "Unsupported application or packet dimensions",
        /// No RMI host-download function at the supplied address.
        Loader=>"RMI host download unavailable",
        /// Unsupported touch layout.
        Format => "Unsupported touch layout",
    }
    /// Device faults.
    pub enum Fault {
        /// I²C transfer error.
        I2c(i2c::ErrorKind) => "I2C {}",
        /// SPI transfer error.
        Bus(hw::error::Kind) => "SPI {:?}",
        /// Invalid message header or continuation.
        Packet => "Invalid message header or continuation",
        /// Unexpected sequence.
        Sequence => "Unexpected sequence",
        /// Packet CRC.
        Crc => "Packet CRC",
        /// Command failed.
        Status(u8) => "status {:#x}",
        /// Unexpected controller reset.
        Reset => "Unexpected controller reset",
        /// A reset or firmware transition returned another part.
        Identity => "Part changed during transition",
        /// An application or configuration readback disagreed.
        Verify(u32)=>"Flash verification failed at {:#x}",
        /// Bad touch report.
        Report => "Bad touch report",
        /// Heatmap encoding.
        Heatmap => "Heatmap encoding",
    }
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
