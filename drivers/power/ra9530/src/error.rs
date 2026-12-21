//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Command port idle.
        Command => "Command port idle",
        /// Power mode transition.
        Mode => "Power mode transition",
        /// Extended power renegotiation.
        Extended => "Extended power renegotiation",
        /// Proprietary mode change.
        Proprietary => "Proprietary mode change",
        /// Requested proprietary power.
        Power => "Requested proprietary power",
        /// Communication channel completion.
        Message => "Communication channel completion",
        /// Transmitter recovery.
        Exit => "Transmitter recovery",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid converter state.
        State => "Invalid converter state",
        /// Out of range or nonrepresentable power setting.
        Limits => "Out of range or nonrepresentable power setting",
        /// Malformed power packet.
        Packet => "Malformed power packet",
        /// Invalid or short message buffer.
        Buffer => "Invalid or short message buffer",
        /// Invalid foreign object detection table.
        Fod => "Invalid foreign object detection table",
        /// Invalid or conflicting physical line assignment.
        Lines=>"Wireless power GPIO assignment",
        /// No attempts configured.
        Retries => "No attempts configured",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported receiver.
        Id(u16) => "Receiver ID {:#06x}",
        /// Unsupported output offset or absent control line.
        Pin(u8)=>"Wireless output {}",
        /// Unknown power mode.
        Mode(u8) => "Power mode {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// External line failure.
        Pin(hw::Kind)=>"Wireless GPIO ({:?})",
        /// Transmitter or power budget changed.
        Peer=>"Wireless transmitter changed",
        /// Unexpectedly active receiver after termination.
        Powered=>"Wireless output still enabled",
        /// Reverse supply permission is missing.
        Reverse=>"Wireless boost not ready",
        /// Adapter fault.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// Unexpected power mode.
        Mode(u8) => "Power mode {:#x}",
        /// Power or connection lost.
        Lost => "Power or connection lost",
        /// Protection event.
        Protection(u16) => "Protection flags {:#06x}",
        /// Receiver calibration incomplete.
        Calibration => "Receiver calibration incomplete",
        /// FOD table verification failed.
        Fod => "FOD table verification failed",
        /// Setting verification failed.
        Readback(u16) => "Readback mismatch at {:#06x}",
        /// Power request refused.
        Negotiation(u8) => "Power negotiation status {:#x}",
        /// Communication channel error.
        Channel => "Communication channel error",
        /// Packet CRC mismatch.
        Crc => "Packet CRC mismatch",
        /// Invalid inbound message length.
        Length(u16) => "Inbound length {}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
