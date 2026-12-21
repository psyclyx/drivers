//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Host transmission or matching response.
        Exchange => "Host transmission or matching response",
        /// One nanoapp fragment.
        Load => "One nanoapp fragment",
        /// Reliable delivery status.
        Delivery => "Reliable delivery status",
        /// Completion of a debug dump.
        Dump => "Completion of a debug dump",
        /// Space for a host notification.
        Publish => "Space for a host notification",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// Transaction or acknowledgement still pending.
        Busy => "Transaction or acknowledgement still pending",
        /// Insufficient packet or receipt storage.
        Storage => "Insufficient packet or receipt storage",
        /// Message is invalid in this direction or context.
        Request => "Message is invalid in this direction or context",
        /// Message encoding failed.
        Encoding(flatbuffers::Error) => "Encoding failed {:?}",
        /// Payload exceeds negotiated size.
        Length => "Payload exceeds negotiated size",
        /// Malformed nanoapp header.
        Header => "Malformed nanoapp header",
        /// Invalid or out-of-order fragment.
        Fragment => "Invalid or out-of-order fragment",
        /// Invalid endpoint session.
        Session => "Invalid endpoint session",
        /// Delivery window ended.
        Expired => "Delivery window ended",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown CHRE union tag.
        Tag(u8) => "Unsupported CHRE tag {}",
        /// Reliable messages unavailable.
        Reliable => "Reliable messages unavailable",
        /// Unknown nanoapp header version.
        Header(u32) => "Unsupported header version {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Packet transfer failed.
        Transport(hw::Kind) => "Transport fault {:?}",
        /// Malformed CHRE envelope.
        Wire(flatbuffers::Error) => "FlatBuffer failure {:?}",
        /// Unexpected packet length.
        Length(usize) => "Invalid length {}",
        /// Malformed log record.
        Log => "Malformed log record",
        /// Message exceeds declared permissions.
        Permission => "Message exceeds declared permissions",
        /// Dump data count mismatch.
        DumpCount => "Dump data count mismatch",
        /// Nanoapp load rejected.
        Load(u32) => "Rejected fragment {}",
        /// Delivery rejected.
        Delivery(u8) => "Delivery error {}",
        /// Session rejected or closed.
        Session(u8) => "Closed session with reason {}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const REQUEST: Error = Error::Invalid(Invalid::Request);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const LENGTH: Error = Error::Invalid(Invalid::Length);
pub(crate) const FRAGMENT: Error = Error::Invalid(Invalid::Fragment);
pub(crate) const SESSION: Error = Error::Invalid(Invalid::Session);
pub(crate) fn decode(e: flatbuffers::Error) -> Error {
    Error::Device(Fault::Wire(e))
}
pub(crate) fn encode(e: flatbuffers::Error) -> Error {
    Error::Invalid(Invalid::Encoding(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
