//! IMS packet data context management. Activation has a command
//! response and a separate context indication.
//!
//! Protocol reference: libqmi data/qmi-service-imsdcm.json.
use crate::radio::{Short, fields, methods, notices, structure};
/// QRTR IMS data connection manager.
pub const SERVICE: u32 = 0x302;
/// DCM IPv4 family selector.
pub const IPV4: u32 = 0;
/// DCM IPv6 family selector.
pub const IPV6: u32 = 1;

structure! {
    /// IMS connection settings.
    Connection<'a> {
        apn: Short<'a> => "Access point name.",
        kind: u32 => "Connection type.",
        radio: u32 => "Radio access technology.",
        family: u32 => "DCM IP family selector.",
        profile: u32 => "WDS profile number.",
    }
}

fields! {
    /// Activate one IMS packet context.
    Request<'a> {
        required { 0x01 connection: Connection<'a> => "Access settings." }
        optional {
            0x10 sequence: u32 => "Host correlation number.",
            0x11 subscription: u32 => "Subscription identifier.",
            0x12 slot: u32 => "Slot identifier.",
            0x13 instance: u32 => "DCM instance.",
        }
    }
}

fields! {
    /// Activation response.
    #[derive(Debug, Default)]
    Pending {
        required {}
        optional {
            0x10 id: u8 => "Packet context identifier.",
            0x11 sequence: u32 => "Host correlation number.",
            0x12 instance: u32 => "DCM instance.",
        }
    }
}

structure! {
    /// Context address.
    Address<'a> {
        family: u32 => "DCM IP family selector.",
        address: Short<'a> => "Assigned IP address text.",
    }
}

fields! {
    /// Context activation indication.
    Context<'a> {
        required { 0x01 id: u8 => "Packet context identifier." }
        optional {
            0x10 sequence: u32 => "Host correlation number.",
            0x11 address: Address<'a> => "Assigned IP address.",
            0x12 instance: u32 => "DCM instance.",
        }
    }
}

fields! {
    /// Deactivate one IMS packet context.
    #[derive(Debug)]
    Close {
        required { 0x01 id: u8 => "Packet context identifier." }
        optional { 0x10 instance: u32 => "DCM instance." }
    }
}

fields! {
    /// Context deactivation response.
    #[derive(Debug, Default)]
    Closed {
        required {}
        optional {
            0x10 id: u8 => "Packet context identifier.",
            0x11 instance: u32 => "DCM instance.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Request a packet context.
    Activate 0x0020 (Request<'a> => Pending)
    /// Release a packet context.
    Deactivate 0x0021 (Close => Closed)
}

notices! { SERVICE, 'a;
    /// Packet context activation result.
    Activated 0x0020 (Context<'a>)
}
