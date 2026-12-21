//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// APR transmit space.
        Space => "APR transmit space",
        /// CVD response.
        Reply => "CVD response",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid lifecycle or voice state.
        State => "Invalid lifecycle or voice state",
        /// A command or resource is still active.
        Busy => "A command or resource is still active",
        /// Insufficient storage.
        Space => "Insufficient storage",
        /// Wrong session, endpoint or attachment.
        Connection => "Wrong session, endpoint or attachment",
        /// Invalid CVD command.
        Request(q6::Error) => "Invalid CVD command {:?}",
        /// Invalid APR command.
        Header(apr::Error) => "Invalid APR command {:?}",
        /// Invalid DMA allocation or range.
        Memory => "Invalid DMA allocation or range",
        /// Wrong memory mapping or role.
        Mapping => "Wrong memory mapping or role",
        /// DSP owns this memory.
        Owned => "DSP owns this memory",
        /// Inactive or incompatible PCM tap.
        Tap => "Inactive or incompatible PCM tap",
        /// The selected CVD revision or CVP API lacks this feature.
        Version => "The selected CVD revision or CVP API lacks this feature",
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
        Payload(q6::Error) => "CVD response {:?}",
        /// Invalid datagram length.
        Length => "Invalid datagram length",
        /// Invalid or duplicate remote handle.
        Identity => "Invalid or duplicate remote handle",
        /// DSP rejected a command.
        Status(u32) => "DSP status {:#x}",
        /// Unexpected transfer notification.
        Event => "Unexpected transfer notification",
        /// Invalid shared buffer extent.
        Extent => "Invalid shared buffer extent",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const SPACE: Error = Error::Invalid(Invalid::Space);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const MAPPING: Error = Error::Invalid(Invalid::Mapping);
pub(crate) const CONNECT: Error = Error::Invalid(Invalid::Connection);
pub(crate) const OWNED: Error = Error::Invalid(Invalid::Owned);
pub(crate) const TAP: Error = Error::Invalid(Invalid::Tap);
pub(crate) const EVENT: Error = Error::Device(Fault::Event);
pub(crate) const EXTENT: Error = Error::Device(Fault::Extent);
pub(crate) const IDENTITY: Error = Error::Device(Fault::Identity);
pub(crate) fn request(e: q6::Error) -> Error {
    Error::Invalid(Invalid::Request(e))
}
pub(crate) fn header(e: apr::Error) -> Error {
    Error::Invalid(Invalid::Header(e))
}
pub(crate) fn envelope(e: apr::Error) -> Error {
    Error::Device(Fault::Envelope(e))
}
pub(crate) fn payload(e: q6::Error) -> Error {
    Error::Device(Fault::Payload(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
