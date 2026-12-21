//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unexpected panel state.
        State => "Unexpected panel state",
        /// Truncated or invalid command descriptor.
        Header => "Truncated or invalid command descriptor",
        /// Invalid packet length or direction.
        Packet => "Invalid packet length or direction",
        /// Required command set is empty.
        Empty => "Required command set is empty",
        /// Incompatible DSI or compression settings.
        Link => "Invalid DSI panel link",
        /// Invalid status test.
        Check => "Invalid status test",
        /// Backlight level outside configured range.
        Level => "Backlight level outside configured range",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported transport flags.
        Flags(u8) => "MDSS flags {:#x}",
        /// Missing CABC table.
        Cabc => "Missing CABC table",
        /// No status read configured.
        Status => "No status read configured",
        /// Backlight uses an external controller.
        External => "Backlight uses an external controller",
    }
    /// Device faults.
    pub enum Fault {
        /// DSI host failure.
        Bus(hw::error::Kind) => "DSI {:?}",
        /// Reset line failure.
        Gpio => "Reset line failure",
        /// Supply control failed.
        Power(hw::Kind) => "Panel supply {:?}",
        /// Incomplete status response.
        Short => "Incomplete status response",
        /// Unexpected panel status.
        Status(u8) => "Panel status {:#x}",
    }
}
pub(crate) fn bus(e: impl dsi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}

pub(crate) fn gpio(e: impl hw::error::BusError) -> Error {
    if e.bus_kind() == hw::Kind::Gone {
        Error::Gone
    } else {
        Error::Device(Fault::Gpio)
    }
}
