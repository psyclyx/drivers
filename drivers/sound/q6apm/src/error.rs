//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space in the GPR transmit queue.
        Space => "Space in the GPR transmit queue",
        /// Command completion.
        Reply => "AudioReach command completion",
        /// Audio process manager readiness.
        Ready => "Audio process manager readiness",
        /// Clock or core vote.
        Vote => "LPASS resource vote",
        /// Rendered end of playback.
        Rendered => "Rendered end of playback",
        /// Coherent ring position.
        Position => "Coherent ring position",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// Channel or remote resource already in use.
        Busy => "Channel or remote resource already in use",
        /// Insufficient packet or event storage.
        Space => "Insufficient packet or event storage",
        /// Event queue full.
        Full => "Event queue full",
        /// Invalid AudioReach request.
        Request(audioreach::Error) => "AudioReach request {:?}",
        /// Invalid GPR address or length.
        Header(gpr::Error) => "GPR request {:?}",
        /// Wrong or stale ticket.
        Ticket => "Wrong or stale GPR ticket",
        /// Resource belongs to another reset generation.
        Peer => "Resource belongs to another reset generation",
        /// Generation space exhausted.
        Epoch => "Generation space exhausted",
        /// Module instance is not part of the graph.
        Endpoint => "Module instance is not part of the graph",
        /// Wrong number of sub-graph identifiers.
        Graph => "Sub-graph count differs from the description",
        /// Invalid DMA buffer or mapping.
        Memory => "Invalid DMA buffer or mapping",
        /// Invalid DMA period or frame count.
        Period => "Invalid DMA period or frame count",
        /// Wrong, busy or stale DMA slot.
        Slot => "Wrong, busy or stale DMA slot",
        /// Wrong stream direction.
        Direction => "Wrong stream direction",
        /// Range outside buffer or sample data.
        Range => "Range outside buffer or sample data",
        /// Conflicting or invalid LPASS resource.
        Clock => "Conflicting or invalid LPASS resource",
        /// Peer still owns this storage.
        Ownership => "Peer still owns this storage",
        /// The ring needs a new host cursor.
        Realign => "Ring position requires realignment",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Requested clock unavailable.
        Clock => "Requested clock unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// GPR transport failed.
        Transport(hw::Kind) => "GPR transport {:?}",
        /// Malformed GPR message.
        Envelope(gpr::Error) => "GPR response {:?}",
        /// Malformed AudioReach message.
        Payload(audioreach::Error) => "AudioReach response {:?}",
        /// DSP rejected a command.
        Status(u32) => "DSP status {:#x}",
        /// Invalid transport packet length.
        Length => "Invalid transport packet length",
        /// Data reply does not match request.
        Mismatch => "Data reply does not match request",
        /// Control reply blocked by queued events.
        Saturated => "Control reply blocked by queued events",
        /// Invalid ring position.
        Position => "Invalid ring position",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const PEER: Error = Error::Invalid(Invalid::Peer);
pub(crate) const ENDPOINT: Error = Error::Invalid(Invalid::Endpoint);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const RANGE: Error = Error::Invalid(Invalid::Range);
pub(crate) const PERIOD: Error = Error::Invalid(Invalid::Period);
pub(crate) const DIRECTION: Error = Error::Invalid(Invalid::Direction);
pub(crate) fn request(e: audioreach::Error) -> Error {
    Error::Invalid(Invalid::Request(e))
}
pub(crate) fn payload(e: audioreach::Error) -> Error {
    Error::Device(Fault::Payload(e))
}
pub(crate) fn header(e: gpr::Error) -> Error {
    Error::Invalid(Invalid::Header(e))
}
pub(crate) fn envelope(e: gpr::Error) -> Error {
    Error::Device(Fault::Envelope(e))
}
pub(crate) fn status(code: u32) -> Error {
    Error::Device(Fault::Status(code))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Error::Device(Fault::Transport(kind)),
    }
}
