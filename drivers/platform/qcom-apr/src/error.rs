//! Router errors and diagnostic labels.
hw::errors! {
    /// Wait and discarded-message labels.
    pub enum Wait{
        /// Transport receive.
        Receive => "APR receive",
        /// Packet without a local binding.
        Unbound => "Unbound APR destination",
        /// Invalid framing.
        Framing => "Malformed APR packet",
        /// Foreign peer.
        Domain => "APR domain mismatch",
    }
    /// Request errors.
    pub enum Invalid{
        /// Invalid, overlapping or missing bindings.
        Binding => "Invalid or ambiguous APR binding",
        /// No such local endpoint.
        Endpoint => "Unknown APR endpoint",
        /// Invalid storage or insufficient receive space.
        Storage => "Invalid APR packet storage",
        /// Router lifecycle violation or undrained packets.
        State => "APR router is not in the required state",
        /// Packet cannot originate from this port.
        Route => "APR source or destination mismatch",
        /// Malformed transmit packet.
        Packet(apr::Error) => "Invalid outbound APR packet {:?}",
    }
    /// Peer or transport errors.
    pub enum Fault{
        /// Underlying messaging failure.
        Transport(hw::Kind) => "APR transport {:?}",
        /// Transport claimed more bytes than supplied.
        Length => "Invalid transport receive length",
        /// Malformed incoming packet.
        Packet(apr::Error) => "Invalid inbound APR packet {:?}",
        /// Invalid source or destination.
        Route => "Invalid APR address",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const ENDPOINT: Error = Error::Invalid(Invalid::Endpoint);
