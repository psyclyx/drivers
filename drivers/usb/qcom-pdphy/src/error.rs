//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// PD message completion.
        Transmit => "PD message completion",
        /// reset signal completion.
        Signal => "reset signal completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// PHY not running.
        State => "PHY not running",
        /// transmitter occupied.
        Busy => "transmitter occupied",
        /// receive buffer occupied.
        Pending => "receive buffer occupied",
        /// invalid BIST mode.
        Mode => "invalid BIST mode",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// unavailable SOP destination.
        Target(u8) => "unsupported frame {}",
        /// unknown received reset signal.
        Signal(u8) => "unknown signal {}",
    }
    /// Device faults.
    pub enum Fault {
        /// CC or physical supply controller failed.
        Lines(hw::Kind) => "CC provider ({:?})",
        /// The parent IRQ handler failed.
        Interrupt(hw::Kind) => "IRQ provider ({:?})",
        /// SPMI adapter failure.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// malformed packet.
        Packet(usb_pd::Error) => "PD error {:?}",
        /// bad receive count.
        Size(u8) => "RX_SIZE {}",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
