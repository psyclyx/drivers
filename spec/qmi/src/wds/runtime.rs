//! Active network parameters and counters.
use super::profile::{Gprs, Id, Umts};
use crate::{
    packed::Sequence,
    radio::{Long, Short, fields, structure},
};

structure! {
    /// Current air interface channel rates.
    #[derive(Debug)]
    Channels {
        tx: u32 => "Uplink bits per second.",
        rx: u32 => "Downlink bits per second.",
        peak_tx: u32 => "Maximum uplink bits per second.",
        peak_rx: u32 => "Maximum downlink bits per second.",
    }
}

fields! {
    /// Channel rate response.
    #[derive(Debug)]
    Rates {
        required { 0x01 rates: Channels => "Channel throughput limits." }
        optional {}
    }
}

fields! {
    /// Packet statistics selector.
    #[derive(Debug, PartialEq, Eq)]
    Counters {
        required {
            0x01 mask: u32 => "Requested packet, error, overflow, octet and drop counters.",
        }
        optional {}
    }
}

/// All ten selectable packet statistics.
pub const ALL_COUNTERS: u32 = 0x03ff;
fields! {
    /// Packet service statistics.
    #[derive(Debug, Default)]
    Statistics {
        required {}
        optional {
            0x10 tx_packets: u32 => "Successful transmissions.",
            0x11 rx_packets: u32 => "Successful receptions.",
            0x12 tx_errors: u32 => "Transmission errors.",
            0x13 rx_errors: u32 => "Receive errors.",
            0x14 tx_overflows: u32 => "Transmit overflows.",
            0x15 rx_overflows: u32 => "Receive overflows.",
            0x19 tx_bytes: u64 => "Bytes transmitted successfully.",
            0x1a rx_bytes: u64 => "Bytes received successfully.",
            0x1b previous_tx: u64 => "Bytes sent in the last session.",
            0x1c previous_rx: u64 => "Bytes received in the last session.",
            0x1d tx_drops: u32 => "Packets dropped on transmit.",
            0x1e rx_drops: u32 => "Packets dropped on receive.",
        }
    }
}

fields! {
    /// Active IP configuration selector.
    #[derive(Debug, Default)]
    Requested {
        required {}
        optional { 0x10 mask: u32 => "Requested settings bitmap." }
    }
}

/// Individual bits for [`Requested::mask`].
pub mod mask {
    /// Profile identifier.
    pub const PROFILE: u32 = 1;
    /// Profile name.
    pub const NAME: u32 = 1 << 1;
    /// Packet context type.
    pub const PDP: u32 = 1 << 2;
    /// Access point name.
    pub const APN: u32 = 1 << 3;
    /// Resolver addresses.
    pub const DNS: u32 = 1 << 4;
    /// Granted service quality.
    pub const QOS: u32 = 1 << 5;
    /// Account identifier.
    pub const USERNAME: u32 = 1 << 6;
    /// Authentication mask.
    pub const AUTH: u32 = 1 << 7;
    /// Local IP address.
    pub const ADDRESS: u32 = 1 << 8;
    /// Gateway and subnet mask.
    pub const GATEWAY: u32 = 1 << 9;
    /// P-CSCF acquisition method.
    pub const PCSCF: u32 = 1 << 10;
    /// P-CSCF addresses.
    pub const SERVERS: u32 = 1 << 11;
    /// P-CSCF names.
    pub const NAMES: u32 = 1 << 12;
    /// Maximum packet size.
    pub const MTU: u32 = 1 << 13;
    /// Domain search list.
    pub const SEARCH: u32 = 1 << 14;
    /// Active protocol family.
    pub const FAMILY: u32 = 1 << 15;
    /// IMS core network flag.
    pub const IMCN: u32 = 1 << 16;
    /// Network technology.
    pub const TECHNOLOGY: u32 = 1 << 17;
    /// Operator configuration options.
    pub const PCO: u32 = 1 << 18;

    /// Addressing, resolvers, search domains, protocol and packet size.
    pub const IP: u32 = ADDRESS | GATEWAY | DNS | SEARCH | FAMILY | MTU;
}
structure! {
    /// IPv6 address with prefix length.
    #[derive(Debug, PartialEq, Eq)]
    Ipv6 {
        address: [u8; 16] => "Network-order address bytes.",
        prefix: u8 => "Number of significant network bits.",
    }
}

structure! {
    /// Operator-specific protocol configuration option.
    #[derive(Debug)]
    Operator<'a> {
        mcc: u16 => "Mobile country code.",
        mnc: u16 => "Mobile network code.",
        three_digits: bool => "MNC includes the third digit.",
        info: Short<'a> => "Application-specific bytes.",
        container: u16 => "Container identifier.",
    }
}

fields! {
    /// Parameters granted for this packet session.
    #[derive(Default)]
    Settings<'a> {
        required {}
        optional {
            0x10 name: &'a [u8] => "Profile name.",
            0x11 pdp: u8 => "Context type.",
            0x14 apn: &'a [u8] => "Access point name.",
            0x15 dns: u32 => "IPv4 primary resolver.",
            0x16 dns_alt: u32 => "IPv4 secondary resolver.",
            0x17 umts: Umts => "Granted UMTS service.",
            0x19 gprs: Gprs => "Granted GPRS service.",
            0x1b username: &'a [u8] => "Account name.",
            0x1d auth: u8 => "Authentication method.",
            0x1e address: u32 => "Local IPv4 address.",
            0x1f profile: Id => "Profile in use.",
            0x20 gateway: u32 => "IPv4 next hop.",
            0x21 netmask: u32 => "IPv4 subnet mask.",
            0x22 pcscf: bool => "P-CSCF via protocol configuration options.",
            0x23 servers: Sequence<'a, u32> => "P-CSCF server addresses.",
            0x24 names: Sequence<'a, Long<'a>> => "P-CSCF domain names.",
            0x25 address6: Ipv6 => "Local IPv6 address and prefix.",
            0x26 gateway6: Ipv6 => "IPv6 next hop and prefix.",
            0x27 dns6: [u8; 16] => "IPv6 primary resolver.",
            0x28 dns6_alt: [u8; 16] => "IPv6 secondary resolver.",
            0x29 mtu: u32 => "Maximum IP packet size in bytes.",
            0x2a search: Sequence<'a, Long<'a>> => "Domain search list.",
            0x2b family: u8 => "Active IP family.",
            0x2c imcn: i8 => "IMS core network flag.",
            0x2d technology: u16 => "Extended network technology.",
            0x2f operator: Operator<'a> => "Operator-specific configuration.",
        }
    }
}

fields! {
    /// Active IP parameters changed.
    #[derive(Debug, Default)]
    Changed {
        required {}
        optional { 0x10 mask: u32 => "Changed configuration mask." }
    }
}

fields! {
    /// Packet service dormancy.
    #[derive(Debug, PartialEq, Eq)]
    Dormancy {
        required { 0x01 status: u8 => "Dormancy status code." }
        optional {}
    }
}

fields! {
    /// Legacy bearer type.
    #[derive(Debug)]
    Technology {
        required { 0x01 current: i8 => "Current bearer." }
        optional { 0x10 last: i8 => "Last bearer." }
    }
}

structure! {
    /// Radio bearer descriptor.
    #[derive(Debug,PartialEq,Eq)]
    Bearer {
        network: u8 => "Network family.",
        rat: u32 => "Radio technology mask.",
        options: u32 => "Service option mask.",
    }
}

fields! {
    /// Radio bearer technology.
    #[derive(Debug)]
    Bearers {
        required { 0x01 current: Bearer => "Active bearer." }
        optional { 0x10 last: Bearer => "Previous bearer." }
    }
}

fields! {
    /// PDN throttle query.
    #[derive(Debug, PartialEq, Eq)]
    Network {
        required { 0x01 kind: u8 => "Network family." }
        optional {}
    }
}

structure! {
    /// Retry limits for one access point.
    #[derive(Debug)]
    Throttle<'a> {
        v4: i8 => "IPv4 throttle flag.",
        v6: i8 => "IPv6 throttle flag.",
        v4_ms: u32 => "IPv4 backoff remaining in milliseconds.",
        v6_ms: u32 => "IPv6 backoff remaining in milliseconds.",
        apn: Short<'a> => "Access point name.",
    }
}

fields! {
    /// Packet data retry limits.
    #[derive(Debug, Default)]
    Limits<'a> {
        required {}
        optional { 0x10 limits: Sequence<'a, Throttle<'a>> => "Retry limits by APN." }
    }
}

fields! {
    /// LTE attach context.
    #[derive(Debug, Default)]
    Attach<'a> {
        required {}
        optional {
            0x10 apn: &'a [u8] => "Access point name.",
            0x11 family: u8 => "Supported IP protocol.",
            0x12 over_air: bool => "Over-the-air attach completed.",
        }
    }
}
