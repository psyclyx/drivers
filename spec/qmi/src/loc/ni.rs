//! Network-initiated verification. Deliver the original request to
//! the trusted decision maker. Echo its protocol data exactly when
//! responding. No decision is implied by decoding a notification.
use super::assist::{Ipv4, Ipv6};
use crate::radio::{Octets, Short, fields, structure};

structure! {
    /// VX notification.
    #[derive(Default)]
    Vx<'a> {
        include_qos: u8 => "QoS present.",
        qos: u8 => "Position quality.",
        fixes: u32 => "Requested fixes.",
        interval: u32 => "Fix interval.",
        mode: u32 => "Positioning mode.",
        encoding: u32 => "Requester encoding.",
        requester: Octets<'a, 200> => "Requester ID.",
        timeout: u16 => "Response timeout in seconds.",
    }
}

structure! {
    /// Formatted SUPL identity.
    #[derive(Default)]
    Formatted<'a> {
        format: u32 => "Format selector.",
        value: Octets<'a, 64> => "Encoded bytes.",
    }
}

structure! {
    /// SUPL quality of position.
    #[derive(Default)]
    Quality {
        valid: u8 => "Valid members.",
        horizontal: u8 => "Horizontal accuracy.",
        vertical: u8 => "Vertical accuracy.",
        age: u16 => "Maximum fix age.",
        delay: u8 => "Allowed delay.",
    }
}

structure! {
    /// SUPL server identification.
    #[derive(Default)]
    Endpoint<'a> {
        mask: u8 => "Address types.",
        v4: Ipv4 => "IPv4 address.",
        v6: Ipv6 => "IPv6 address.",
        url: Short<'a> => "URL.",
    }
}

structure! {
    /// SUPL notification.
    #[derive(Default)]
    Supl<'a> {
        valid: u32 => "Valid members.",
        server: Endpoint<'a> => "Server address.",
        session: [u8; 4] => "Server session ID.",
        hash: [u8; 8] => "Request hash.",
        method: u32 => "Positioning method.",
        coding: u32 => "String encoding.",
        requester: Formatted<'a> => "Requester ID.",
        client: Formatted<'a> => "Client name.",
        quality: Quality => "Quality of position.",
        timeout: u16 => "Response timer.",
    }
}

structure! {
    /// UMTS coded identifier.
    #[derive(Default)]
    Coded<'a> {
        coding: u32 => "Data coding scheme.",
        value: Octets<'a, 20> => "Bytes.",
    }
}

structure! {
    /// UMTS control plane request.
    #[derive(Default)]
    Umts<'a> {
        valid: u16 => "Valid members.",
        invoke: u8 => "Invoke ID.",
        coding: u32 => "Notification text encoding.",
        text: Octets<'a, 64> => "Notification text.",
        client: Octets<'a, 20> => "External client address.",
        kind: u32 => "Location type.",
        requester: Coded<'a> => "Requester ID.",
        codeword: Coded<'a> => "Codeword.",
        service: u8 => "LCS service type.",
        timeout: u16 => "Response timer.",
    }
}

structure! {
    /// VX service interaction.
    #[derive(Default)]
    Interaction<'a> {
        request: Vx<'a> => "Original request.",
        kind: u32 => "Interaction type.",
    }
}

structure! {
    /// SUPL v2.
    #[derive(Default)]
    Extension {
        networks: u16 => "Supported networks.",
        trigger: u32 => "Trigger type.",
        systems: u16 => "Supported constellations.",
    }
}

structure! {
    /// Emergency notification.
    #[derive(Default)]
    Emergency<'a> {
        url: Short<'a> => "Emergency server URL.",
    }
}

fields! {
    /// Network-initiated user notification.
    Verify<'a> {
        required { 0x01 kind: u32 => "Notification requirement." }
        optional {
            0x10 vx: Vx<'a> => "VX request.",
            0x11 supl: Supl<'a> => "SUPL request.",
            0x12 umts: Umts<'a> => "UMTS request.",
            0x13 interaction: Interaction<'a> => "VX service interaction.",
            0x14 extension: Extension => "SUPL v2 extension.",
            0x15 emergency: Emergency<'a> => "Emergency endpoint.",
        }
    }
}

fields! {
    /// User decision with original request details.
    Decision<'a> {
        required {
            0x01 response: u32 => "Accept, deny or no response.",
            0x02 kind: u32 => "Original notification requirement.",
        }
        optional {
            0x10 vx: Vx<'a> => "VX request.",
            0x11 supl: Supl<'a> => "SUPL request.",
            0x12 umts: Umts<'a> => "UMTS request.",
            0x13 interaction: Interaction<'a> => "VX service interaction.",
            0x14 extension: Extension => "SUPL v2 extension.",
            0x15 emergency: Emergency<'a> => "Emergency endpoint.",
        }
    }
}

impl<'a> Verify<'a> {
    /// Preserve all original service fields. The caller chooses the response.
    pub const fn answer(self, response: u32) -> Decision<'a> {
        Decision {
            response,
            kind: self.kind,
            vx: self.vx,
            supl: self.supl,
            umts: self.umts,
            interaction: self.interaction,
            extension: self.extension,
            emergency: self.emergency,
        }
    }
}
