//! Quality of service (QoS) flow state for a MAP client.
//!
//! Protocol reference: libqmi data/qmi-service-qos.json.
use crate::{
    data::Endpoint,
    radio::{Bind, Bound, Empty, fields, methods, notices, structure},
};
/// QRTR quality of service.
pub const SERVICE: u32 = 4;

fields! {
    /// Quality of service endpoint binding.
    #[derive(Debug, Default)]
    Mux {
        required {}
        optional {
            0x10 endpoint: Endpoint => "Physical data port.",
            0x11 mux: u8 => "MAP multiplexing number.",
            0x12 direction: u8 => "Flow direction.",
        }
    }
}

fields! {
    /// One packet flow.
    #[derive(Debug, PartialEq, Eq)]
    Flow {
        required { 0x01 id: u32 => "Quality of service flow identifier." }
        optional {}
    }
}

fields! {
    /// Flow status response.
    #[derive(Debug, PartialEq, Eq)]
    Status {
        required { 0x01 status: u8 => "Flow status code." }
        optional {}
    }
}

fields! {
    /// Network QoS support.
    #[derive(Debug, PartialEq, Eq)]
    Network {
        required { 0x01 supported: bool => "Network supports QoS." }
        optional {}
    }
}

structure! {
    /// A flow transition.
    #[derive(Debug,PartialEq,Eq)]
    Event {
        id: u32 => "Flow identifier.",
        status: u8 => "New flow status.",
        event: u8 => "Event code.",
    }
}

fields! {
    /// Flow notification.
    #[derive(Debug, PartialEq, Eq)]
    Transition {
        required { 0x01 change: Event => "Affected flow and new state." }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Reset the QoS client.
    Reset 0x0000 (Empty => Empty)
    /// Query a flow.
    GetFlow 0x0026 (Flow => Status)
    /// Query network support.
    GetNetwork 0x0027 (Empty => Network)
    /// Select a MAP link.
    BindMux 0x002b (Mux => Empty)
    /// Select a subscription.
    BindSubscription 0x002d (Bind => Empty)
    /// Read selected subscription.
    GetSubscription 0x002e (Empty => Bound)
}

notices! { SERVICE, 'a;
    /// Flow state transition.
    Changed 0x0026 (Transition)
    /// Network capability changed.
    NetworkChanged 0x0027 (Network)
}
