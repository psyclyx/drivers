//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Data transmit credit.
        Credit => "NCI connection credit",
        /// Firmware loader APDU response.
        Loader => "ST loader response",
        /// Shutdown mode response.
        Close => "ST shutdown",
        /// NCI command response.
        Response => "NCI command response",
        /// NCI reset notification.
        Reset => "NCI reset notification",
    }
    /// Request errors.
    pub enum Invalid {
        /// A transfer was interrupted. Reset before reusing the endpoint.
        Interrupted => "Interrupted NFC transaction",
        /// A nonzero response deadline lacks a polling interval.
        Timing => "Invalid wait interval",
        /// IRQ or reset wiring does not support this operation.
        Pins => "Invalid IRQ or reset pins",
        /// Truncated or invalid update file or transition.
        Image => "invalid ST update data",
        /// Update target and current hardware do not match.
        Target => "ST target mismatch",
        /// Invalid shared clock register.
        Clock => "Invalid clock pad register",
        /// More receive work must be serviced before sleep.
        Pending => "Pending receive",
        /// Shared reset or routing conflict.
        Package(nfc::Error) => "package {:?}",
        /// Missing credit-bearing connection or reserved static identifier.
        Connection(u8) => "NCI connection {}",
        /// Dynamic connection capacity exhausted.
        Connections => "NCI connection capacity",
        /// Required complete control response capacity.
        Reply(usize) => "NCI reply needs {} bytes",
        /// Invalid managed command.
        Wire(nci::Error) => "NCI command {:?}",
        /// Invalid outbound NCI packet.
        Packet => "Invalid outbound NCI packet",
        /// NCI controller is not running.
        State => "NCI controller is not running",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported NCI version.
        Version(u8) => "NCI version {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// GPIO provider error.
        Gpio(hw::Kind) => "GPIO {:?}",
        /// Shared clock request failed.
        Clock(hw::Kind) => "clock {:?}",
        /// Clock enable did not latch.
        ClockReadback => "clock readback",
        /// I2C adapter failure.
        Bus(i2c::ErrorKind) => "I2C {:?}",
        /// Controller reset while serving an established session.
        Reset => "unexpected controller reset",
        /// Traffic on or interruption of a closed connection.
        Closed(u8) => "NCI connection {} closed",
        /// Unrecognized out-of-reset notification.
        Boot => "invalid ST boot notification",
        /// Loader-response status word.
        Loader(u16) => "ST loader status {:#06x}",
        /// Reset verification did not confirm the requested update.
        Verify => "ST update not verified",
        /// Invalid NCI response.
        Wire(nci::Error) => "NCI {:?}",
        /// Nonzero controller status.
        Status(u8) => "NCI status {:#x}",
        /// Unexpected or malformed NCI response.
        Response => "Unexpected or malformed NCI response",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
pub(crate) fn gpio(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
