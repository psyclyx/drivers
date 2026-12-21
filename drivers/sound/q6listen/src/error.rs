//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// APR transmit space.
        Space => "APR transmit space",
        /// LSM response.
        Reply => "LSM response",
        /// Look-ahead completion.
        Capture => "Look-ahead completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid lifecycle or stream state.
        State => "Invalid lifecycle or stream state",
        /// A command or resource is still active.
        Busy => "A command or resource is still active",
        /// Insufficient storage.
        Space => "Insufficient storage",
        /// Wrong session or detection stage.
        Session => "Wrong session or detection stage",
        /// Unsupported LSM revision or instance.
        Version => "Unsupported LSM revision or instance",
        /// Invalid sound model or duplicate registration.
        Model => "Invalid sound model or duplicate registration",
        /// Invalid DMA allocation or range.
        Memory => "Invalid DMA allocation or range",
        /// Missing or incompatible mapping.
        Mapping => "Missing or incompatible mapping",
        /// Buffer is in use.
        Owned => "Buffer is in use",
        /// Invalid read ticket.
        Ticket => "Invalid read ticket",
        /// Invalid LSM command.
        Request(q6::Error) => "Invalid LSM command {:?}",
        /// Invalid APR command.
        Header(apr::Error) => "Invalid APR command {:?}",
    }
    /// Device faults.
    pub enum Fault {
        /// DSP subsystem reset.
        Reset => "DSP subsystem reset",
        /// APR transport failure.
        Transport(hw::Kind) => "APR transport {:?}",
        /// Malformed APR packet.
        Envelope(apr::Error) => "APR response {:?}",
        /// Malformed service payload.
        Payload(q6::Error) => "LSM response {:?}",
        /// Invalid datagram length.
        Length => "Invalid datagram length",
        /// Invalid or duplicate remote handle.
        Identity => "Invalid or duplicate remote handle",
        /// DSP rejected a command.
        Status(u32) => "DSP status {:#x}",
        /// DSP rejected an audio transfer.
        Read(u32) => "Read status {:#x}",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const SESSION: Error = Error::Invalid(Invalid::Session);
pub(crate) const VERSION: Error = Error::Invalid(Invalid::Version);
pub(crate) const MODEL: Error = Error::Invalid(Invalid::Model);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const MAPPING: Error = Error::Invalid(Invalid::Mapping);
pub(crate) const OWNED: Error = Error::Invalid(Invalid::Owned);
pub(crate) const TICKET: Error = Error::Invalid(Invalid::Ticket);
pub(crate) fn request(e: q6::Error) -> Error {
    Error::Invalid(Invalid::Request(e))
}
pub(crate) fn payload(e: q6::Error) -> Error {
    Error::Device(Fault::Payload(e))
}
pub(crate) fn envelope(e: apr::Error) -> Error {
    Error::Device(Fault::Envelope(e))
}
pub(crate) fn header(e: apr::Error) -> Error {
    Error::Invalid(Invalid::Header(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
