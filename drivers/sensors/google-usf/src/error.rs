//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Host transmission or correlated reply.
        Transaction => "Host transmission or correlated reply",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in the current state.
        State => "Operation invalid in the current state",
        /// The second logical channel has no reassembly storage.
        Lane => "Second logical channel unavailable",
        /// Invalid packet or subscription storage.
        Storage => "Invalid packet or subscription storage",
        /// Transaction or subscriptions active.
        Busy => "Transaction or subscriptions active",
        /// Invalid control argument.
        Request => "Invalid control argument",
        /// Cannot encode control message.
        Encoding(flatbuffers::Error) => "Encoding failure {:?}",
        /// Subscription belongs to another instance or is obsolete.
        Lease => "Subscription belongs to another instance or is obsolete",
        /// No free subscription slot.
        Full => "No free subscription slot",
        /// Transaction or subscription identity space exhausted.
        Exhausted => "Transaction or subscription identity space exhausted",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown compact format.
        Format(u32) => "Compact format {}",
        /// Fragments inside reassembled packets.
        Nested => "Fragments inside reassembled packets",
    }
    /// Device faults.
    pub enum Fault {
        /// Packet transport failed.
        Transport(hw::Kind) => "Transport failure {:?}",
        /// Malformed nested message.
        FlatBuffer(flatbuffers::Error) => "FlatBuffer failure {:?}",
        /// Packet length or assembly extent invalid.
        Length(usize) => "Invalid length {}",
        /// Unexpected fragment order or extent.
        Sequence => "Unexpected fragment order or extent",
        /// Batch traversal limit exceeded.
        Budget => "Batch traversal limit exceeded",
        /// Malformed request or reply.
        Envelope => "Malformed request or reply",
        /// Invalid compact sample frame.
        Compact => "Invalid compact sample frame",
        /// Invalid or reused sampling identifier.
        Sampling => "Invalid or reused sampling identifier",
        /// USF server rejected request.
        Status(u32) => "USF status {}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const REQUEST: Error = Error::Invalid(Invalid::Request);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const LEASE: Error = Error::Invalid(Invalid::Lease);
pub(crate) const ENVELOPE: Error = Error::Device(Fault::Envelope);
pub(crate) const SEQUENCE: Error = Error::Device(Fault::Sequence);
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn decode(e: flatbuffers::Error) -> Error {
    Error::Device(Fault::FlatBuffer(e))
}
pub(crate) fn encode(e: flatbuffers::Error) -> Error {
    Error::Invalid(Invalid::Encoding(e))
}
