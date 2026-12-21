//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid Speedy channel or register bank.
        Selector => "Invalid Speedy channel or register bank",
        /// Empty transfer or register wrap.
        Range => "Empty transfer or register wrap",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Only indexed register transfers are supported.
        Message => "Only indexed register transfers are supported",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware transport failure.
        Transport(hw::Kind) => "Firmware service {:?}",
        /// Firmware rejected register operation.
        Status(u8) => "Speedy status {:#04x}",
    }
}
impl i2c::FaultKind for Fault {
    fn bus_kind(&self) -> i2c::ErrorKind {
        match self {
            Self::Transport(hw::Kind::Timeout) => i2c::ErrorKind::Timeout,
            Self::Transport(hw::Kind::Gone) => i2c::ErrorKind::Gone,
            Self::Transport(hw::Kind::Invalid) => i2c::ErrorKind::Invalid,
            Self::Transport(hw::Kind::Unsupported) => i2c::ErrorKind::Unsupported,
            Self::Transport(hw::Kind::Device) | Self::Status(_) => i2c::ErrorKind::Io,
        }
    }
}
pub(crate) fn bus(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
