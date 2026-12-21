//! Multi-subscription, registration, bearer preferences and network time.
//! Wire reference: GobiConnectionMgmtAPIStructs.h, NAS definitions.
use super::{Digits, SERVICE, operator, selection, serving, signal};
use crate::{
    packed::Sequence,
    radio::{Empty, Short, fields, methods, notices, structure},
};
fields! {
    /// Network access client selection.
    #[derive(Debug)]
    Binding {
        required { 0x01 subscription: u8 => "Subscription index." }
        optional {}
    }
}

fields! {
    /// Standby and primary service preferences.
    #[derive(Debug, Default)]
    Preference {
        required {}
        optional {
            0x10 mode: u8 => "Standby selection.",
            0x11 priority: u8 => "Priority subscription.",
            0x12 data: u8 => "Default data subscription.",
            0x13 voice: u8 => "Default voice subscription.",
        }
    }
}

fields! {
    /// Current standby configuration.
    #[derive(Debug, Default)]
    Standby {
        required {}
        optional {
            0x10 mode: u8 => "Standby selection.",
            0x11 priority: u8 => "Priority subscription.",
            0x12 active: u8 => "Active subscription.",
            0x13 data: u8 => "Default data subscription.",
            0x14 voice: u8 => "Default voice subscription.",
        }
    }
}

structure! {
    /// Standby state.
    #[derive(Debug)]
    StandbyInfo {
        mode: u8 => "Standby selection.",
        priority: u8 => "Priority subscription.",
        active: u8 => "Active subscription.",
        data: u8 => "Default data subscription.",
    }
}

fields! {
    /// Standby state update.
    #[derive(Debug, Default)]
    Changes {
        required {}
        optional {
            0x10 info: StandbyInfo => "Current state.",
            0x11 voice: u8 => "Default voice subscription.",
        }
    }
}

fields! {
    /// Current service roles.
    #[derive(Debug, Default)]
    Info {
        required {}
        optional {
            0x10 priority: bool => "Is the priority subscription.",
            0x11 active: bool => "Subscription active.",
            0x12 data: bool => "Used for default data.",
            0x13 voice: u32 => "Voice system identifier.",
        }
    }
}

fields! {
    /// Updated service roles.
    #[derive(Debug, Default)]
    Roles {
        required {}
        optional {
            0x10 priority: u8 => "Priority subscription.",
            0x11 active: u8 => "Subscription activity.",
            0x12 data: bool => "Used for default data.",
            0x13 voice: u32 => "Voice system identifier.",
        }
    }
}

fields! {
    /// Supported radio modes by subscription.
    #[derive(Debug, Default)]
    Modes {
        required {}
        optional {
            0x10 primary: u16 => "Primary subscription mask.",
            0x11 secondary: u16 => "Secondary subscription mask.",
            0x12 tertiary: u16 => "Tertiary subscription mask.",
        }
    }
}

fields! {
    /// Air interface error rates.
    #[derive(Debug, Default)]
    Errors {
        required {}
        optional {
            0x10 cdma: u16 => "CDMA frame errors.",
            0x11 hdr: u16 => "EVDO packet errors.",
            0x12 gsm: u8 => "GSM bit errors.",
            0x13 wcdma: u8 => "WCDMA block errors.",
            0x14 td: u8 => "TD-SCDMA block errors.",
        }
    }
}

structure! {
    /// IMS registration for one service.
    #[derive(Debug, PartialEq, Eq)]
    Registration {
        kind: u32 => "Service type, zero for voice and one for messaging.",
        registered: bool => "Registered.",
    }
}

fields! {
    /// IMS registration report.
    #[derive(Debug)]
    Registrations<'a> {
        required {
            0x01 radio: u8 => "Radio interface.",
            0x02 states: Sequence<'a, Registration> => "Registration states.",
        }
        optional {}
    }
}

structure! {
    /// Preferred IMS services on an interface.
    #[derive(Debug, PartialEq, Eq)]
    Access {
        radio: u8 => "Radio interface.",
        services: u64 => "Voice and SMS mask.",
    }
}

fields! {
    /// Current IMS service preference.
    #[derive(Debug, Default)]
    Ims {
        required {}
        optional { 0x10 preference: Access => "Preferred services." }
    }
}

fields! {
    /// IMS service update.
    #[derive(Debug)]
    ImsEvent {
        required { 0x01 preference: Access => "Preferred services." }
        optional {}
    }
}

fields! {
    /// Manual network selection policy.
    #[derive(Debug, Default)]
    Mode {
        required {}
        optional { 0x10 restricted: bool => "Manual selection restricted." }
    }
}

fields! {
    /// Runtime card selection.
    #[derive(Debug, Default)]
    Runtime {
        required {}
        optional {
            0x10 current: u8 => "Active selection.",
            0x11 preference: u8 => "Preferred selection.",
        }
    }
}

fields! {
    /// Managed roaming information.
    #[derive(Debug, Default)]
    Roaming {
        required {}
        optional { 0x10 radio: u8 => "Radio interface." }
    }
}

fields! {
    /// EVDO session closed.
    #[derive(Debug)]
    Closed {
        required { 0x01 reason: u32 => "Session closure reason." }
        optional {}
    }
}

structure! {
    /// Service provider.
    #[derive(Debug)]
    Provider<'a> {
        encoding: u8 => "Encoding scheme.",
        name: Short<'a> => "Encoded name.",
    }
}

fields! {
    /// Current public network names.
    #[derive(Debug, Default)]
    Names<'a> {
        required {}
        optional {
            0x10 plmn: Digits => "Country and network codes.",
            0x11 provider: Provider<'a> => "Service provider.",
            0x12 short: operator::Text<'a> => "Short name.",
            0x13 long: operator::Text<'a> => "Long name.",
            0x14 group: u32 => "Closed subscriber group identifier.",
            0x15 display: operator::Display => "Display flags.",
            0x16 network: u32 => "Home network indicator.",
        }
    }
}

fields! {
    /// Selection of available names.
    #[derive(Debug)]
    Report {
        required { 0x01 all: bool => "Return all available names." }
        optional {}
    }
}

fields! {
    /// Multimedia broadcast service status.
    #[derive(Debug, Default)]
    Current {
        required {}
        optional {
            0x10 enabled: bool => "Enabled.",
            0x11 trace: i16 => "Trace identifier.",
        }
    }
}

fields! {
    /// Broadcast service status change.
    #[derive(Debug)]
    Broadcast {
        required { 0x01 enabled: bool => "Enabled." }
        optional { 0x10 trace: i16 => "Trace identifier." }
    }
}

fields! {
    /// Active channel update.
    #[derive(Debug)]
    Band {
        required { 0x01 band: signal::Band => "Radio, band and channel." }
        optional {}
    }
}

fields! {
    /// LTE time broadcast.
    #[derive(Debug, Default)]
    Sib16 {
        required {}
        optional {
            0x10 acquired: u32 => "Time availability.",
            0x11 utc: serving::Utc => "Network UTC.",
            0x12 absolute: u64 => "Absolute time.",
            0x13 leap: i8 => "Leap seconds.",
            0x14 offset: i8 => "Time zone offset.",
            0x15 daylight: u8 => "Daylight saving adjustment.",
        }
    }
}

fields! {
    /// Temporary EVDO address.
    TemporaryId {
        required { 0x01 value: [u8; 16] => "Unicast access terminal identifier." }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Query manual network constraints.
    GetMode 0x003b (Empty => Mode)
    /// Query runtime card selection.
    GetRuntime 0x0041 (Empty => Runtime)
    /// Associate a network access client.
    Bind 0x0045 (Binding => Empty)
    /// Query available modes by subscription.
    GetModes 0x0049 (Empty => Modes)
    /// Select standby and service defaults.
    SetStandby 0x004b (Preference => Empty)
    /// Read error rates.
    GetErrors 0x0052 (Empty => Errors)
    /// Read standby configuration.
    GetStandby 0x005c (Empty => Standby)
    /// Read multicast service state.
    GetBroadcast 0x0063 (Empty => Current)
    /// Report IMS registration by interface.
    UpdateIms 0x0072 (Registrations<'a> => Empty)
    /// Read IMS preferences.
    GetIms 0x0073 (Empty => Ims)
    /// Configure network name events.
    SetReporting 0x0075 (Report => Empty)
    /// Read current service roles.
    GetInfo 0x007c (Empty => Info)
    /// Read LTE broadcast time.
    GetSib16 0x007e (Empty => Sib16)
}

notices! { SERVICE, 'a;
    /// System preference update.
    SelectionChanged 0x0034 (selection::Current<'a>)
    /// Manual network selection policy.
    ModeChanged 0x003c (Mode)
    /// Managed roaming state.
    ManagedRoaming 0x0046 (Roaming)
    /// New standby preferences.
    StandbyChanged 0x0047 (Changes)
    /// Updated subscription information.
    RolesChanged 0x0048 (Roles)
    /// Error rate report.
    ErrorsChanged 0x0053 (Errors)
    /// EVDO disconnect.
    SessionClosed 0x0054 (Closed)
    /// EVDO temporary identifier changed.
    TemporaryIdChanged 0x0055 (TemporaryId)
    /// Current network names.
    NamesChanged 0x0061 (Names<'a>)
    /// Multimedia broadcast state.
    BroadcastChanged 0x0064 (Broadcast)
    /// Active channel change.
    BandChanged 0x0066 (Band)
    /// Runtime card preference.
    RuntimeChanged 0x006a (Runtime)
    /// IMS preference update.
    ImsChanged 0x0074 (ImsEvent)
    /// Emergency state ready.
    EmergencyReady 0x007b (Empty)
    /// LTE time update.
    Sib16Changed 0x007f (Sib16)
}
