//! Router errors and diagnostic labels.
hw::errors! {
    /// Wait and discarded-message labels.
    pub enum Wait{
        /// Transport receive.
        Receive => "GPR receive",
        /// Packet without a local binding.
        Unbound => "Unbound GPR destination",
        /// Invalid framing.
        Framing => "Malformed GPR packet",
        /// Foreign peer.
        Domain => "GPR domain mismatch",
    }
    /// Request errors.
    pub enum Invalid{
        /// Invalid, overlapping or missing bindings.
        Binding => "Invalid or ambiguous GPR binding",
        /// No such local endpoint.
        Endpoint => "Unknown GPR endpoint",
        /// Invalid storage or insufficient receive space.
        Storage => "Invalid GPR packet storage",
        /// Router lifecycle violation or undrained packets.
        State => "GPR router is not in the required state",
        /// Packet cannot originate from this port.
        Route => "GPR source or destination mismatch",
        /// Malformed transmit packet.
        Packet(gpr::Error) => "Invalid outbound GPR packet {:?}",
    }
    /// Peer or transport errors.
    pub enum Fault{
        /// Underlying messaging failure.
        Transport(hw::Kind) => "GPR transport {:?}",
        /// Transport claimed more bytes than supplied.
        Length => "Invalid transport receive length",
        /// Malformed incoming packet.
        Packet(gpr::Error) => "Invalid inbound GPR packet {:?}",
        /// Invalid source or destination.
        Route => "Invalid GPR address",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const ENDPOINT: Error = Error::Invalid(Invalid::Endpoint);
