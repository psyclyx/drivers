//! Wireless data service (WDS). Use one service client per mux and IP
//! family. A packet handle belongs to the client that started the session.
//! IPv4 fields are numeric addresses encoded little endian. IPv6 fields
//! keep their sixteen network-order bytes.
//!
//! Protocol reference: libqmi data/qmi-service-wds.json.
use crate::{
    data::Endpoint,
    radio::{Bind, Bound, Empty, Supported, Transaction, fields, methods, notices, structure},
};
pub mod events;
pub mod profile;
pub mod runtime;

/// QRTR wireless data service.
pub const SERVICE: u32 = 1;
/// IPv4 packet service.
pub const IPV4: u8 = 4;
/// IPv6 packet service.
pub const IPV6: u8 = 6;
/// Let the network select the packet family.
pub const ANY: u8 = 8;
/// Disconnected service state.
pub const DISCONNECTED: u8 = 1;
/// Service ready to pass packets.
pub const CONNECTED: u8 = 2;
/// Packet service temporarily suspended.
pub const SUSPENDED: u8 = 3;
/// Authentication is in progress.
pub const AUTHENTICATING: u8 = 4;

fields! {
    /// MAP endpoint binding.
    #[derive(Debug, Default)]
    Mux {
        required {}
        optional {
            0x10 endpoint: Endpoint => "Data port on the physical transport.",
            0x11 mux: u8 => "MAP multiplexing number.",
            0x13 client: u32 => "Optional tethered-client selector.",
        }
    }
}

fields! {
    /// Legacy data port binding.
    #[derive(Debug, PartialEq, Eq)]
    Port {
        required { 0x01 port: u16 => "Data port number." }
        optional {}
    }
}

fields! {
    /// Family preference on this service client.
    #[derive(Debug, PartialEq, Eq)]
    Family {
        required { 0x01 family: u8 => "WDS IP family code." }
        optional {}
    }
}

fields! {
    /// Optional WDS event groups.
    #[derive(Debug, Default)]
    Indications {
        required {}
        optional {
            0x12 settings: bool => "IP configuration changes.",
            0x19 profiles: bool => "Profile creation, modification and deletion.",
        }
    }
}

fields! {
    /// Arguments to a packet service activation.
    #[derive(Default)]
    StartSettings<'a> {
        required {}
        optional {
            0x10 dns: u32 => "Preferred primary DNS address.",
            0x11 dns_alt: u32 => "Preferred secondary DNS address.",
            0x12 nbns: u32 => "Preferred primary NetBIOS server.",
            0x13 nbns_alt: u32 => "Preferred secondary NetBIOS server.",
            0x14 apn: &'a [u8] => "Access point name.",
            0x15 address: u32 => "Preferred IPv4 address.",
            0x16 auth: u8 => "Authentication mask, PAP in bit zero and CHAP in bit one.",
            0x17 username: &'a [u8] => "Authentication name.",
            0x18 password: &'a [u8] => "Authentication credential.",
            0x19 family: u8 => "IP family preference.",
            0x30 technologies: u8 => "Permitted network families, 3GPP and 3GPP2 in bits zero and one.",
            0x31 profile: u8 => "3GPP profile index.",
            0x32 profile_3gpp2: u8 => "3GPP2 profile index.",
            0x33 autoconnect: bool => "Enable automatic reconnection.",
            0x34 technology: u16 => "Extended network technology.",
            0x35 call_type: u8 => "Data call type.",
        }
    }
}

fields! {
    /// Successful packet service activation.
    #[derive(Debug, PartialEq, Eq)]
    Started {
        required { 0x01 handle: u32 => "Packet data handle." }
        optional {}
    }
}

structure! {
    /// Extended call termination detail.
    #[derive(Debug, PartialEq, Eq)]
    Reason {
        domain: u16 => "Reason code namespace.",
        cause: i16 => "Code within the selected namespace.",
    }
}

fields! {
    /// Termination detail on an activation failure.
    #[derive(Debug, Default, PartialEq, Eq)]
    End {
        required {}
        optional {
            0x10 reason: u16 => "General failure code.",
            0x11 detail: Reason => "Protocol-specific cause.",
        }
    }
}

fields! {
    /// Packet session to disconnect.
    #[derive(Debug)]
    StopSettings {
        required { 0x01 handle: u32 => "Handle from the successful activation." }
        optional {
            0x10 disable_autoconnect: bool => "Clear the automatic reconnection setting.",
        }
    }
}

fields! {
    /// Current packet service state.
    #[derive(Debug, PartialEq, Eq)]
    LinkStatus {
        required { 0x01 state: u8 => "Connection state." }
        optional {}
    }
}

structure! {
    /// Service transition.
    #[derive(Debug, PartialEq, Eq)]
    Change {
        state: u8 => "Connection state.",
        reconfigure: bool => "IP configuration must be read again.",
    }
}

fields! {
    /// Packet service status event.
    #[derive(Debug, PartialEq, Eq)]
    LinkChange {
        required { 0x01 change: Change => "Transition and reconfiguration flag." }
        optional {
            0x10 reason: u16 => "General failure code.",
            0x11 detail: Reason => "Protocol-specific cause.",
            0x12 family: u8 => "IP family affected.",
            0x14 bearer: u8 => "Bearer identifier.",
            0x15 xlat: bool => "Modem translation support.",
            0x34 technology: u16 => "Extended network technology.",
        }
    }
}

fields! {
    /// Automatic session policy fields.
    #[derive(Debug)]
    Autoconnect {
        required { 0x01 status: u8 => "Service-defined mode." }
        optional { 0x10 roaming: u8 => "Policy while roaming." }
    }
}

methods! { SERVICE, 'a;
    /// Reset this WDS client.
    Reset 0x0000 (Empty => Empty)
    /// Configure periodic statistics and bearer reporting.
    Configure 0x0001 (events::Selection => Empty)
    /// Abort an asynchronous WDS transaction.
    Abort 0x0002 (Transaction => Empty)
    /// Select service notifications.
    Register 0x0003 (Indications => Empty)
    /// Discover supported WDS messages.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Activate a packet data session.
    Start 0x0020 (StartSettings<'a> => Started)
    /// Deactivate an existing packet data session.
    Stop 0x0021 (StopSettings => Empty)
    /// Read connection state.
    GetStatus 0x0022 (Empty => LinkStatus)
    /// Obtain current and maximum channel rates.
    GetRates 0x0023 (Empty => runtime::Rates)
    /// Read packet counters.
    GetStatistics 0x0024 (runtime::Counters => runtime::Statistics)
    /// Request packet dormancy.
    Dormant 0x0025 (Empty => Empty)
    /// Request active service.
    Active 0x0026 (Empty => Empty)
    /// Create a data profile.
    CreateProfile 0x0027 (profile::Create<'a> => profile::Key)
    /// Update selected profile parameters.
    EditProfile 0x0028 (profile::Edit<'a> => profile::Result)
    /// Delete a profile by index.
    DeleteProfile 0x0029 (profile::Key => profile::Result)
    /// List profile identifiers and names.
    ListProfiles 0x002a (profile::Filter => profile::List<'a>)
    /// Read a specific profile.
    GetProfile 0x002b (profile::Key => profile::Settings<'a>)
    /// Read default settings for a profile class.
    GetDefaults 0x002c (profile::Class => profile::Settings<'a>)
    /// Query the active IP configuration.
    GetSettings 0x002d (runtime::Requested => runtime::Settings<'a>)
    /// Read packet dormancy.
    GetDormancy 0x0030 (Empty => runtime::Dormancy)
    /// Read the automatic session setting.
    GetAutoconnect 0x0034 (Empty => Autoconnect)
    /// Read the current and previous bearer types.
    GetTechnology 0x0037 (Empty => runtime::Technology)
    /// Read the current and previous bearer descriptors.
    GetBearer 0x0044 (Empty => runtime::Bearers)
    /// Read the default profile number.
    GetDefaultIndex 0x0049 (profile::DefaultKey => profile::Index)
    /// Select the default profile number.
    SetDefaultIndex 0x004a (profile::DefaultIndex => profile::Result)
    /// Select IP family for this client.
    SetFamily 0x004d (Family => Empty)
    /// Configure automatic reconnection.
    SetAutoconnect 0x0051 (Autoconnect => Empty)
    /// Query per-APN throttling.
    GetThrottle 0x006c (runtime::Network => runtime::Limits<'a>)
    /// Read the LTE attach parameters.
    GetAttach 0x0085 (Empty => runtime::Attach<'a>)
    /// Clear packet counters.
    ResetStatistics 0x0086 (Empty => Empty)
    /// Select a legacy data port.
    BindPort 0x0089 (Port => Empty)
    /// Read the LTE attach profile count limit.
    GetAttachLimit 0x0092 (Empty => profile::Limit)
    /// Supply LTE attach profile numbers.
    SetAttachList 0x0093 (profile::SetAttach<'a> => Empty)
    /// Read active and pending attach profiles.
    GetAttachList 0x0094 (Empty => profile::Attach<'a>)
    /// Select a physical endpoint and MAP number.
    BindMux 0x00a2 (Mux => Empty)
    /// Register to observe profile changes.
    WatchProfiles 0x00a7 (profile::Watch<'a> => Empty)
    /// Select a subscription.
    BindSubscription 0x00af (Bind => Empty)
    /// Read the selected subscription.
    GetSubscription 0x00b0 (Empty => Bound)
}

notices! { SERVICE, 'a;
    /// Selected WDS events.
    Event 0x0001 (events::Report<'a>)
    /// Packet service transition.
    StatusChanged 0x0022 (LinkChange)
    /// Changed IP parameters.
    SettingsChanged 0x008c (runtime::Changed)
    /// LTE attach list action completion.
    AttachDone 0x0093 (profile::Attached)
    /// Profile database change.
    ProfileChanged 0x00a8 (profile::Changed)
}
