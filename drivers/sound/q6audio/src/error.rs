//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space in the APR transmit queue.
        Space => "Space in the APR transmit queue",
        /// APR command completion.
        Reply => "APR command completion",
        /// ADSP audio service readiness.
        Ready => "ADSP audio service readiness",
        /// Rendered end of playback.
        Rendered => "Rendered end of playback",
        /// Coherent shared stream position.
        Position => "Coherent shared stream position",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// The shared stream needs a confirmed ring cursor after a late poll.
        Realign => "shared PCM position requires realignment",
        /// Channel or remote resource already in use.
        Busy => "Channel or remote resource already in use",
        /// Insufficient packet or event storage.
        Space => "Insufficient packet or event storage",
        /// Event queue full.
        Full => "Event queue full",
        /// Invalid AVS request.
        Request(q6::Error) => "AVS request {:?}",
        /// Invalid APR route or length.
        Header(apr::Error) => "APR request {:?}",
        /// Wrong or stale APR ticket.
        Ticket => "Wrong or stale APR ticket",
        /// Resource belongs to another reset generation.
        Peer => "Resource belongs to another reset generation",
        /// Generation space exhausted.
        Epoch => "Generation space exhausted",
        /// Incompatible stream, port or session.
        Endpoint => "Incompatible stream, port or session",
        /// Incompatible AVS parameter layout.
        Layout => "Incompatible AVS parameter layout",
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
        /// Conflicting or invalid LPASS clock mapping.
        Clock => "Conflicting or invalid LPASS clock mapping",
        /// Peer still owns this storage.
        Ownership => "Peer still owns this storage",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Requested clock unavailable.
        Clock => "Requested clock unavailable",
        /// Missing ADSP audio service.
        Service => "Missing ADSP audio service",
    }
    /// Device faults.
    pub enum Fault {
        /// APR transport failed.
        Transport(hw::Kind) => "APR transport {:?}",
        /// Malformed APR message.
        Envelope(apr::Error) => "APR response {:?}",
        /// Malformed AVS message.
        Payload(q6::Error) => "AVS response {:?}",
        /// ADSP rejected a command.
        Status(u32) => "ADSP status {:#x}",
        /// Invalid transport packet length.
        Length => "Invalid transport packet length",
        /// DSP subsystem restarted.
        Reset => "DSP subsystem restarted",
        /// Data reply does not match request.
        Mismatch => "Data reply does not match request",
        /// Control reply blocked by queued events.
        Saturated => "Control reply blocked by queued events",
        /// Invalid shared buffer position.
        Position => "Invalid shared buffer position",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const PEER: Error = Error::Invalid(Invalid::Peer);
pub(crate) const ENDPOINT: Error = Error::Invalid(Invalid::Endpoint);
pub(crate) fn request(e: q6::Error) -> Error {
    Error::Invalid(Invalid::Request(e))
}
pub(crate) fn payload(e: q6::Error) -> Error {
    Error::Device(Fault::Payload(e))
}
pub(crate) fn header(e: apr::Error) -> Error {
    Error::Invalid(Invalid::Header(e))
}
pub(crate) fn envelope(e: apr::Error) -> Error {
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
