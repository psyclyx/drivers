//! Errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Room for a message on the link.
        Send => "Secure Processor to take a message",
        /// Response with the number of the request.
        Response => "Secure Processor response",
    }
    /// Request errors.
    pub enum Invalid {
        /// The channel is closed, or already open.
        State => "Channel is not in this state",
        /// A server cannot send requests, nor a client responses.
        Role => "Channel has the other role",
        /// A message has 1 to 268 bytes.
        Length => "Message length",
        /// The address of a buffer does not fit into the message.
        Offset => "Buffer address outside the message",
        /// The caller's buffer is too short. The message is lost.
        Space => "Receive buffer too short",
        /// The table holds seven applications.
        Applications => "Too many application measurements",
    }
    /// Device faults.
    pub enum Fault {
        /// Link failure.
        Transport(hw::Kind) => "Secure Processor link {:?}",
        /// A message without content.
        Wire => "Empty Secure Processor message",
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
