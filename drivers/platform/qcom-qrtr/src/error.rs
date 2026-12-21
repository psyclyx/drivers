//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote router handshake.
        Hello => "Remote router handshake",
        /// Remote service registration.
        Service => "Remote service registration",
        /// Link shutdown.
        Shutdown => "Link shutdown",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid node, buffers, timing or table capacity.
        Config => "Invalid node, buffers, timing or table capacity",
        /// Invalid, duplicate or unbound socket.
        Endpoint => "Invalid, duplicate or unbound socket",
        /// Message or output buffer size.
        Length => "Message or output buffer size",
        /// Router not in the required state.
        State => "Router not in the required state",
        /// Invalid source or destination address.
        Address => "Invalid source or destination address",
        /// Socket already bound to another peer.
        Busy => "Socket already bound to another peer",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown wire version.
        Version => "Unknown wire version",
        /// Unsupported router command.
        Command => "Unsupported router command",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Transport(hw::Kind) => "Transport failure {:?}",
        /// Invalid transport length.
        Length => "Invalid transport length",
        /// Malformed incoming packet.
        Frame(qrtr::Error) => "Bad frame {:?}",
        /// Peer address or route mismatch.
        Route => "Peer address or route mismatch",
        /// Service table exhausted.
        Directory => "Service table exhausted",
        /// Receive slot too short.
        Overflow => "Receive slot too short",
    }
}
pub(crate) fn link(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn frame(e: qrtr::Error) -> Error {
    match e {
        qrtr::Error::Version => Error::Unsupported(Unsupported::Version),
        qrtr::Error::Kind => Error::Unsupported(Unsupported::Command),
        _ => Error::Device(Fault::Frame(e)),
    }
}
