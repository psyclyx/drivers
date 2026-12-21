//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space on RPM channel.
        Send => "Space on RPM channel",
        /// Acknowledgement from RPM.
        Reply => "Acknowledgement from RPM",
    }
    /// Request errors.
    pub enum Invalid {
        /// RPM channel not active.
        State => "RPM channel not active",
        /// Outstanding request or unflushed sleep votes.
        Busy => "Outstanding request or unflushed sleep votes",
        /// Request or response buffer too small.
        Buffer => "Request or response buffer too small",
        /// Resource ID out of range.
        Resource => "Resource ID out of range",
        /// Empty or duplicate RPM fields.
        Fields => "Empty or duplicate RPM fields",
        /// Sleep buffer capacity exhausted.
        Sleep => "Sleep buffer capacity exhausted",
        /// Reserved message ID.
        Id => "Reserved message ID",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown message header tag.
        Format(u64) => "RPM tag {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Packet transport failed.
        Transport(hw::Kind) => "Packet transport {:?}",
        /// Malformed acknowledgement.
        Reply => "Malformed acknowledgement",
        /// Unknown firmware resource.
        Missing => "Unknown firmware resource",
        /// Firmware rejected a request.
        Rejected(u32) => "RPM rejection {:#x}",
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
