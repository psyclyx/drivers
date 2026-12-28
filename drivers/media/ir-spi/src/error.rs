//! Pattern and bus errors.
hw::errors! {
    /// Caller errors.
    pub enum Invalid {
        /// SPI clock outside 1 to 10 MHz.
        Clock => "SPI clock",
        /// Carrier outside 20 to 60 kHz.
        Carrier => "carrier frequency",
        /// Duty divisor outside 2 to 16.
        Duty => "carrier duty",
        /// Empty pattern or too many entries.
        Pattern => "pattern length",
        /// Image beyond the largest message.
        Long => "pattern duration",
        /// Image buffer too small.
        Buffer => "image buffer",
        /// A burst or its recovery is outstanding.
        State => "transmitter state",
    }
    /// Transfer faults.
    pub enum Fault {
        /// Underlying SPI error.
        Bus(hw::error::Kind) => "SPI {:?}",
    }
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
