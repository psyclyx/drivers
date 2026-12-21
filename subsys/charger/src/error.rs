//! Negotiation errors.
use hw::{Kind, error::BusError};

hw::errors! {
    /// Protocol waits.
    pub enum Wait {
        /// First source advertisement.
        Capabilities => "source capabilities",
        /// Acceptance of the request.
        Response => "PD response",
        /// Source output settled.
        Power => "PS_RDY",
        /// Partner allows us to initiate an exchange.
        Arbitration => "sink transmit permission",
        /// Structured command response.
        Vendor => "structured VDM reply",
        /// Partner swap sequence.
        Swap => "peer power transition",
    }
    /// Invalid local inputs.
    pub enum Invalid{
        /// Port closed, busy or recovering.
        State => "PD port state",
        /// Unavailable in this role.
        Role => "PD role",
        /// Invalid source, cable or load limit.
        Limits => "power limits",
        /// Invalid retry or refresh schedule.
        Time => "PD timing",
        /// Message, position or role mismatch.
        Packet(usb_pd::Error) => "PD packet ({:?})",
        /// Caller must drain an unsolicited message first.
        Pending => "pending partner event",
        /// Caller attempted to retry before tSinkRequest.
        Retry => "sink request holdoff",
        /// Invalid alternate mode.
        Mode => "alternate mode",
    }
    /// Features unavailable on this link.
    pub enum Unsupported{
        /// Negotiated revision lacks requested feature.
        Revision => "Power Delivery revision",
        /// No mutually supported offer.
        Offer => "power offer",
        /// No common pin or mode.
        Mode => "partner mode",
        /// A power-limited APDO needs Source PDP.
        Power => "missing Source PDP",
    }
    /// Protocol and provider faults.
    pub enum Fault{
        /// The packet transport failed.
        Phy(Kind) => "PD transport ({:?})",
        /// Link lost framing, roles or ordering.
        Protocol => "PD protocol",
        /// A packet was dropped or malformed.
        Lost => "PD receive failure",
        /// Hard reset invalidated the active contract.
        Reset => "PD hard reset",
        /// Physical detach.
        Detached => "PD disconnected",
        /// Hardware fast role swap requires immediate handling.
        Fast => "fast role swap",
        /// The peer rejected the request.
        Reject => "request rejected",
        /// The peer asked for a retry.
        Wait => "peer requested wait",
        /// Retry count exhausted.
        Failed => "no GoodCRC",
        /// Transmission lost arbitration.
        Discard => "transmission discarded",
        /// A different packet arrived. Drain it before further requests.
        Preempted => "unsolicited packet",
        /// Keepalive deadline elapsed.
        Expired => "PPS expired",
        /// Supply output did not transition safely.
        Power => "power transition",
        /// The peer requested soft reset.
        Soft => "soft reset",
        /// The peer reports a protection trip.
        Protection => "source protection",
        /// Local mux, AUX or display handoff failed.
        Route(Kind) => "display route ({:?})",
        /// Mismatched structured VDM.
        Vendor => "VDM reply",
    }
}
pub(crate) fn bus(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Phy(k).into(),
    }
}
pub(crate) fn local(e: usb_pd::Error) -> Error {
    Invalid::Packet(e).into()
}
pub(crate) fn peer(_: usb_pd::Error) -> Error {
    Fault::Protocol.into()
}
