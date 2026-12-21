//! Boot, bus and report errors.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Touch-to-display bridge completion.
        Display=>"display bridge",
        /// Reset state in event buffer.
        Boot => "firmware ready",
        /// Host command consumption.
        Command => "host command",
    }
    /// Caller errors.
    pub enum Invalid {
        /// Operation requires a running controller.
        State => "touch state",
        /// Malformed image, bad CRC footer, offsets or SRAM range.
        Image => "NT36672C firmware",
    }
    /// Unsupported controller.
    pub enum Unsupported {
        /// Trim ID does not select the NT36675 memory map.
        Trim => "chip trim",
    }
    /// Controller faults.
    pub enum Fault {
        /// Bootloader reported a CRC mismatch.
        Crc(u8)=>"boot CRC flags {:#x}",
        /// Bridge completed without controller acknowledgement.
        Display=>"display recovery rejected",
        /// Underlying SPI error.
        Bus(hw::error::Kind) => "SPI {:?}",
        /// Firmware information block is inconsistent.
        Version => "firmware version",
        /// Device request to reload SRAM.
        Watchdog => "touch watchdog",
        /// Bad packet checksum.
        Checksum => "event checksum",
        /// Duplicate slot or malformed object.
        Object => "touch object",
    }
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
