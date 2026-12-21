//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Sensor connection handshake.
        Connect => "Sensor connection handshake",
        /// Sensor request response.
        Exchange => "Sensor request response",
        /// Dynamic sensor ID reports.
        Discovery => "Sensor discovery",
        /// Sensor flush completion.
        Flush => "Sensor flush completion",
        /// Publication of client disconnect.
        Disconnect => "Publication of client disconnect",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// Exchange, flush or active subscription pending.
        Busy => "Exchange, flush or active subscription pending",
        /// Insufficient buffer or subscription space.
        Storage => "Insufficient buffer or subscription space",
        /// Invalid sensor request or policy.
        Request => "Invalid sensor request or policy",
        /// Request encoding failed.
        Encoding(protobuf::Error) => "Encoding failed {:?}",
        /// QMI request framing failed.
        Envelope(qmi::Error) => "Framing failed {:?}",
        /// Message exceeds service limit.
        Length => "Message exceeds service limit",
        /// No active subscription.
        Stream => "No active subscription",
        /// Region, access size or descriptor does not match this channel.
        Mapping => "Invalid direct-channel mapping",
        /// Stale service invocation.
        Ticket => "Unknown direct-channel ticket",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Version query unavailable on this channel.
        Version => "Version query unavailable on this channel",
        /// The selected channel has no structured Android ring.
        Reporting => "Channel has no structured ring",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Transport(hw::Kind) => "Transport failure {:?}",
        /// Invalid packet length.
        Length(usize) => "Packet length {}",
        /// Malformed QMI message.
        Qmi(qmi::Error) => "Malformed QMI {:?}",
        /// Malformed protocol buffer.
        Protocol(protobuf::Error) => "Malformed protobuf {:?}",
        /// Unexpected or ambiguous envelope.
        Envelope => "Unexpected or ambiguous envelope",
        /// Connection rejected.
        Refused => "Connection rejected",
        /// QMI service failure.
        Service(u16) => "QMI error {}",
        /// Sensor request failed.
        Rejected(u32) => "Sensor status {}",
        /// Reply violates the session contract.
        Sequence => "Reply violates the session contract",
        /// Malformed shared sensor record.
        Record => "Malformed direct sensor event",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const REQUEST: Error = Error::Invalid(Invalid::Request);
pub(crate) const LENGTH: Error = Error::Invalid(Invalid::Length);
pub(crate) const STREAM: Error = Error::Invalid(Invalid::Stream);
pub(crate) const ENVELOPE: Error = Error::Device(Fault::Envelope);
pub(crate) const SEQUENCE: Error = Error::Device(Fault::Sequence);
pub(crate) fn decode(e: protobuf::Error) -> Error {
    Error::Device(Fault::Protocol(e))
}
pub(crate) fn encode(e: protobuf::Error) -> Error {
    match e {
        protobuf::Error::Capacity => STORAGE,
        _ => Error::Invalid(Invalid::Encoding(e)),
    }
}
pub(crate) fn frame(e: qmi::Error) -> Error {
    Error::Device(Fault::Qmi(e))
}
pub(crate) fn head(e: qmi::Error) -> Error {
    Error::Invalid(Invalid::Envelope(e))
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
