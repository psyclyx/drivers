//! WDS profiles, attach lists and profile notifications.
use crate::{
    Builder, Message, ServiceError, ServiceResult,
    packed::{self, Element, Sequence},
    radio::{Fields, Short, fields, structure},
};

structure! {
    /// Profile identifier.
    #[derive(Debug,PartialEq,Eq)]
    Id {
        kind: u8 => "Profile family, zero for 3GPP.",
        index: u8 => "Stored profile number.",
    }
}

fields! {
    /// Profile selection.
    #[derive(Debug, PartialEq, Eq)]
    Key {
        required { 0x01 id: Id => "Selected profile." }
        optional {}
    }
}

fields! {
    /// Default profile class.
    #[derive(Debug, PartialEq, Eq)]
    Class {
        required { 0x01 kind: u8 => "Profile family." }
        optional {}
    }
}

fields! {
    /// Restrict the list to one profile family.
    #[derive(Debug, Default)]
    Filter {
        required {}
        optional { 0x10 kind: u8 => "Family filter." }
    }
}

structure! {
    /// Profile directory entry.
    #[derive(Debug)]
    Entry<'a> {
        id: Id => "Profile to query.",
        name: Short<'a> => "Display name.",
    }
}

fields! {
    /// Stored profiles.
    #[derive(Debug)]
    List<'a> {
        required { 0x01 entries: Sequence<'a, Entry<'a>> => "Profile directory." }
        optional {}
    }
}

fields! {
    /// Profile operation result.
    #[derive(Debug, Default)]
    Result {
        required {}
        optional { 0xe0 extended: u16 => "Extended service error." }
    }
}

structure! {
    /// UMTS service quality.
    #[derive(Debug)]
    Umts {
        class: u8 => "Traffic class.",
        max_up: u32 => "Maximum uplink bitrate.",
        max_down: u32 => "Maximum downlink bitrate.",
        min_up: u32 => "Guaranteed uplink bitrate.",
        min_down: u32 => "Guaranteed downlink bitrate.",
        ordered: u8 => "Delivery order.",
        size: u32 => "Maximum service data unit.",
        sdu_errors: u8 => "SDU error ratio.",
        bit_errors: u8 => "Residual bit error ratio.",
        erroneous: u8 => "Erroneous SDU delivery.",
        delay: u32 => "Transfer delay.",
        priority: u32 => "Traffic handling priority.",
    }
}

structure! {
    /// UMTS service with signaling flag.
    #[derive(Debug)]
    Signaling {
        qos: Umts => "Service quality.",
        signaling: i8 => "Signaling indication.",
    }
}

structure! {
    /// GPRS service quality.
    #[derive(Debug)]
    Gprs {
        precedence: u32 => "Precedence class.",
        delay: u32 => "Delay class.",
        reliability: u32 => "Reliability class.",
        peak: u32 => "Peak throughput class.",
        mean: u32 => "Mean throughput class.",
    }
}

structure! {
    /// LTE service quality.
    #[derive(Debug)]
    Lte {
        class: u8 => "QoS class identifier.",
        min_down: u32 => "Guaranteed downlink bitrate.",
        max_down: u32 => "Maximum downlink bitrate.",
        min_up: u32 => "Guaranteed uplink bitrate.",
        max_up: u32 => "Maximum uplink bitrate.",
    }
}

structure! {
    /// VLAN identifier interval.
    #[derive(Debug)]
    Vlan {
        first: u16 => "First VLAN.",
        last: u16 => "Last VLAN.",
    }
}

fields! {
    /// Stored profile or changes to a profile.
    #[derive(Default)]
    Settings<'a> {
        required {}
        optional {
            0x10 name: &'a [u8] => "Profile display name.",
            0x11 pdp: u8 => "PDP type.",
            0x12 headers: u8 => "Header compression.",
            0x13 compression: u8 => "Data compression.",
            0x14 apn: &'a [u8] => "Access point name.",
            0x15 dns: u32 => "Preferred IPv4 resolver.",
            0x16 dns_alt: u32 => "Alternate IPv4 resolver.",
            0x17 umts: Umts => "Requested UMTS service.",
            0x18 umts_min: Umts => "Minimum UMTS service.",
            0x19 gprs: Gprs => "Requested GPRS service.",
            0x1a gprs_min: Gprs => "Minimum GPRS service.",
            0x1b username: &'a [u8] => "Account name.",
            0x1c password: &'a [u8] => "Authentication credential.",
            0x1d auth: u8 => "Authentication mask.",
            0x1e address: u32 => "Preferred IPv4 address.",
            0x1f pcscf_pco: bool => "P-CSCF via protocol configuration options.",
            0x20 access: u8 => "Access control setting.",
            0x21 pcscf_dhcp: bool => "P-CSCF via DHCP.",
            0x22 imcn: bool => "IMS core network flag.",
            0x25 context: u8 => "PDP context number.",
            0x26 secondary: bool => "Secondary PDP context.",
            0x27 primary: u8 => "Associated primary PDP context.",
            0x28 address6: [u8; 16] => "Preferred IPv6 address.",
            0x29 signaling: Signaling => "Requested service with signaling option.",
            0x2a signaling_min: Signaling => "Minimum service with signaling option.",
            0x2b dns6: [u8; 16] => "Preferred IPv6 resolver.",
            0x2c dns6_alt: [u8; 16] => "Alternate IPv6 resolver.",
            0x2d allocation: u8 => "Address allocation.",
            0x2e lte: Lte => "LTE quality parameters.",
            0x2f disabled: bool => "APN disabled.",
            0x3e disallow_roaming: bool => "Disable while roaming.",
            0x50 vlan: Vlan => "VLAN range.",
            0xdd apn_types: u64 => "Access point type mask.",
            0xde clat: bool => "IPv4 translation on an IPv6 network.",
            0xdf delegation: bool => "IPv6 prefix delegation.",
        }
    }
}

/// Profile creation and modification use the same optional settings.
/// Tag one supplies a profile family on create and a full key on edit.
#[derive(Clone, Copy)]
pub struct Change<'a, K> {
    /// Profile family or identifier.
    pub key: K,
    /// Only supplied settings are written.
    pub settings: Settings<'a>,
}
/// Create in a selected family.
pub type Create<'a> = Change<'a, u8>;
/// Modify an existing profile.
pub type Edit<'a> = Change<'a, Id>;
impl<'a, K: Element<'a>> Fields<'a> for Change<'a, K> {
    fn read(msg: Message<'a>, extra: &[u8]) -> ServiceResult<Self> {
        if !extra.is_empty() {
            return Err(ServiceError::Unexpected(msg.header));
        }
        Ok(Self {
            key: packed::read(msg.bytes(1)?, 1)?,
            settings: Settings::read(msg, &[1])?,
        })
    }
    fn put(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        packed::write(w, 1, &self.key)?;
        self.settings.put(w)
    }
}
structure! {
    /// Default profile selection.
    #[derive(Debug)]
    Selector {
        kind: u8 => "Profile type.",
        family: u8 => "Profile family.",
    }
}

fields! {
    /// Default profile number query.
    #[derive(Debug)]
    DefaultKey {
        required { 0x01 selector: Selector => "Default to query." }
        optional {}
    }
}

structure! {
    /// Default profile choice.
    #[derive(Debug)]
    Selection {
        selector: Selector => "Default to change.",
        index: u8 => "New default profile number.",
    }
}

fields! {
    /// Default profile number request.
    #[derive(Debug)]
    DefaultIndex {
        required { 0x01 selection: Selection => "Default profile choice." }
        optional {}
    }
}

fields! {
    /// Default profile number response.
    #[derive(Debug, PartialEq, Eq)]
    Index {
        required { 0x01 index: u8 => "Stored profile number." }
        optional {}
    }
}

fields! {
    /// LTE attach profile capacity.
    #[derive(Debug, Default)]
    Limit {
        required {}
        optional { 0x10 max: u8 => "Maximum attach PDNs." }
    }
}

fields! {
    /// LTE attach profile changes.
    #[derive(Debug)]
    SetAttach<'a> {
        required { 0x01 profiles: Sequence<'a, u16> => "Ordered profile numbers." }
        optional { 0x10 action: u32 => "Requested attach action." }
    }
}

fields! {
    /// LTE attach PDN selection.
    #[derive(Debug, Default)]
    Attach<'a> {
        required {}
        optional {
            0x10 current: Sequence<'a, u16> => "Active profile numbers.",
            0x11 pending: Sequence<'a, u16> => "Pending profile numbers.",
        }
    }
}

fields! {
    /// LTE attach action completion.
    #[derive(Debug, PartialEq, Eq)]
    Attached {
        required { 0x01 result: u8 => "Action result." }
        optional {}
    }
}

fields! {
    /// Profile event filter.
    #[derive(Debug, Default)]
    Watch<'a> {
        required {}
        optional { 0x10 profiles: Sequence<'a, Id> => "Profiles to monitor." }
    }
}

structure! {
    /// A profile database operation.
    #[derive(Debug)]
    Event {
        id: Id => "Profile identifier.",
        event: u8 => "Operation code.",
    }
}

fields! {
    /// A profile database event.
    #[derive(Debug, Default)]
    Changed {
        required {}
        optional { 0x10 change: Event => "Affected profile and operation." }
    }
}
