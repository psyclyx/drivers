//! Assistance servers, clock and orbit data, and engine settings.
use crate::{
    packed::Sequence,
    radio::{Octets, Short, fields, structure},
};

structure! {
    /// Network time sources.
    TimeServers<'a> {
        delay: u32 => "Delay threshold.",
        servers: Sequence<'a, Short<'a>> => "Server URLs.",
    }
}

fields! {
    /// Time assistance request.
    #[derive(Default)]
    TimeRequest<'a> {
        required {}
        optional { 0x10 info: TimeServers<'a> => "Time server details." }
    }
}

fields! {
    /// Time assistance.
    #[derive(Debug, PartialEq, Eq)]
    Utc {
        required {
            0x01 millis: u64 => "UTC milliseconds since Unix epoch.",
            0x02 error: u32 => "Uncertainty in milliseconds.",
        }
        optional { 0x10 source: i32 => "Time source." }
    }
}

structure! {
    /// Local time offsets.
    #[derive(Debug)]
    Zone {
        dst: u64 => "Summer time offset in seconds.",
        raw: u64 => "Standard offset in seconds.",
    }
}

fields! {
    /// Local time assistance.
    #[derive(Debug)]
    LocalTime {
        required {
            0x01 millis: u64 => "UTC milliseconds since Unix epoch.",
            0x02 zone: Zone => "Offsets from UTC.",
        }
        optional {}
    }
}

structure! {
    /// Orbit assistance transfer bounds.
    #[derive(Debug,Default,PartialEq,Eq)]
    Limits {
        file: u32 => "Total bytes.",
        part: u32 => "Maximum bytes in one part.",
    }
}

structure! {
    /// Orbit refresh schedule.
    #[derive(Debug)]
    FileInfo {
        kind: u32 => "File type.",
        interval: u32 => "Download interval in minutes.",
    }
}

fields! {
    /// Orbit assistance request.
    #[derive(Default)]
    OrbitRequest<'a> {
        required { 0x01 limits: Limits => "Maximum sizes." }
        optional {
            0x10 servers: Sequence<'a, Short<'a>> => "URLs.",
            0x11 mask: u64 => "Servers to refresh.",
            0x12 kind: u32 => "Update type.",
            0x13 period: u32 => "Refresh period in seconds.",
            0x14 file: FileInfo => "File information.",
        }
    }
}

fields! {
    /// Orbit server details.
    #[derive(Default)]
    OrbitSource<'a> {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 limits: Limits => "Maximum sizes.",
            0x11 servers: Sequence<'a, Short<'a>> => "URLs.",
        }
    }
}

structure! {
    /// Orbit validity.
    #[derive(Debug,Default,PartialEq,Eq)]
    Window {
        start: u64 => "Start in UTC milliseconds.",
        hours: u16 => "Duration in hours.",
    }
}

fields! {
    /// Orbit data validity.
    #[derive(Debug)]
    Validity {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 window: Window => "Validity window." }
    }
}

fields! {
    /// One predicted orbit or XTRA part.
    #[derive(Default)]
    Fragment<'a> {
        required {
            0x01 size: u32 => "Total bytes.",
            0x02 parts: u16 => "Number of parts.",
            0x03 part: u16 => "One-based index.",
            0x04 bytes: Octets<'a, 1024> => "Caller-provided data.",
        }
        optional { 0x10 format: u32 => "Data format." }
    }
}

fields! {
    /// Part completion.
    #[derive(Debug, PartialEq, Eq)]
    Receipt {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 part: u16 => "One-based index." }
    }
}

structure! {
    /// IPv4 assistance server.
    #[derive(Debug,Default,PartialEq,Eq)]
    Ipv4 {
        address: u32 => "Address.",
        port: u16 => "Port.",
    }
}

structure! {
    /// IPv6 assistance server.
    #[derive(Debug,Default,PartialEq,Eq)]
    Ipv6 {
        address: [u8; 16] => "Eight little-endian 16-bit address words.",
        port: u32 => "Port.",
    }
}

fields! {
    /// Server configuration.
    #[derive(Default)]
    Server<'a> {
        required { 0x01 kind: u32 => "Server type." }
        optional {
            0x10 v4: Ipv4 => "IPv4 server.",
            0x11 v6: Ipv6 => "IPv6 server.",
            0x12 url: &'a [u8] => "Server URL.",
        }
    }
}

fields! {
    /// Server selector.
    #[derive(Debug, PartialEq, Eq)]
    ServerQuery {
        required { 0x01 kind: u32 => "Server type." }
        optional { 0x10 mask: u8 => "Requested address formats." }
    }
}

fields! {
    /// Assistance server details.
    #[derive(Default)]
    ServerInfo<'a> {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 kind: u32 => "Server type.",
        }
        optional {
            0x10 v4: Ipv4 => "IPv4 server.",
            0x11 v6: Ipv6 => "IPv6 server.",
            0x12 url: &'a [u8] => "Server URL.",
        }
    }
}

fields! {
    /// Engine request for a network connection.
    #[derive(Debug, PartialEq, Eq)]
    LinkRequest {
        required {
            0x01 handle: u32 => "Connection ID.",
            0x02 action: u32 => "Open or close.",
            0x03 network: u32 => "Network type.",
        }
        optional {}
    }
}

structure! {
    /// Network profile.
    Profile<'a> {
        pdn: u32 => "IP family.",
        apn: Octets<'a, 100> => "Access point name.",
    }
}

fields! {
    /// Network connection outcome.
    #[derive(Default)]
    LinkStatus<'a> {
        required {
            0x01 handle: u32 => "Connection ID.",
            0x02 action: u32 => "Open or close.",
            0x03 outcome: u32 => "Request status.",
        }
        optional { 0x10 profile: Profile<'a> => "Access point details." }
    }
}

fields! {
    /// Assisted positioning protocol settings.
    #[derive(Debug, Default)]
    Protocol {
        required {}
        optional {
            0x10 supl_security: bool => "SUPL security policy.",
            0x11 vx: u32 => "VX version.",
            0x12 supl: u32 => "SUPL version.",
            0x13 lpp: u32 => "LPP configuration.",
            0x14 glonass: u32 => "Assisted GLONASS protocols.",
            0x15 hash: u32 => "SUPL hash algorithm.",
            0x16 tls: u32 => "SUPL TLS version.",
            0x17 emergency: u32 => "Emergency positioning protocol.",
            0x18 wifi_timeout: u8 => "Wi-Fi injection timeout.",
        }
    }
}

fields! {
    /// Active assisted positioning settings.
    #[derive(Debug)]
    ProtocolInfo {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 supl_security: bool => "SUPL security policy.",
            0x11 vx: u32 => "VX version.",
            0x12 supl: u32 => "SUPL version.",
            0x13 lpp: u32 => "LPP configuration.",
            0x14 glonass: u32 => "Assisted GLONASS protocols.",
            0x15 hash: u32 => "SUPL hash algorithm.",
            0x16 tls: u32 => "SUPL TLS version.",
            0x17 emergency: u32 => "Emergency positioning protocol.",
            0x18 wifi_timeout: u8 => "Wi-Fi injection timeout.",
        }
    }
}

fields! {
    /// Per-protocol configuration errors.
    #[derive(Debug)]
    ProtocolResult {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 failed: u64 => "Failed settings." }
    }
}

fields! {
    /// Position engine policies.
    #[derive(Debug, Default)]
    Engine {
        required {}
        optional {
            0x10 injection: bool => "Injected position control.",
            0x11 filter: bool => "Satellite filtering.",
            0x12 store: bool => "Retain assistance data.",
            0x13 fast: bool => "Faster first fix.",
        }
    }
}

fields! {
    /// Active position engine policy.
    #[derive(Debug)]
    EngineInfo {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 injection: bool => "Injected position control.",
            0x11 filter: bool => "Satellite filtering.",
            0x12 store: bool => "Retain assistance data.",
            0x13 fast: bool => "Faster first fix.",
        }
    }
}

fields! {
    /// Per-policy errors.
    #[derive(Debug)]
    EngineResult {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 failed: u32 => "Failed settings." }
    }
}

fields! {
    /// Requested policies.
    #[derive(Debug)]
    EngineQuery {
        required { 0x01 mask: u32 => "Settings mask." }
        optional {}
    }
}

structure! {
    /// Satellite data selector.
    #[derive(Debug)]
    DeleteSv {
        id: u16 => "Satellite ID.",
        system: u32 => "Constellation.",
        mask: u8 => "Records.",
    }
}

structure! {
    /// Single-constellation selector.
    #[derive(Debug)]
    DeleteSystemSv {
        id: u16 => "Satellite ID.",
        mask: u8 => "Records.",
    }
}

fields! {
    /// Assistance data deletion request.
    #[derive(Debug)]
    Delete<'a> {
        required { 0x01 all: bool => "Clear all assistance." }
        optional {
            0x10 satellites: Sequence<'a, DeleteSv> => "Satellite records.",
            0x11 gnss: u64 => "GNSS data.",
            0x12 cells: u32 => "Cell database.",
            0x13 clock: u32 => "Clock records.",
            0x14 beidou: Sequence<'a, DeleteSystemSv> => "BeiDou records.",
            0x15 galileo: Sequence<'a, DeleteSystemSv> => "Galileo records.",
        }
    }
}

structure! {
    /// Satellite record selection.
    #[derive(Debug)]
    ConstellationData {
        system: u32 => "Constellation.",
        mask: u32 => "Record types.",
    }
}

fields! {
    /// GNSS service data deletion request.
    #[derive(Debug)]
    DeleteService {
        required { 0x01 all: bool => "Clear all GNSS service data." }
        optional {
            0x10 clock: u32 => "Clock records.",
            0x11 cells: u32 => "Cell database.",
            0x12 common: u32 => "Common data.",
            0x13 satellites: ConstellationData => "Satellite records.",
        }
    }
}
