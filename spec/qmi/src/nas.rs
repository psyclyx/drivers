//! Network access service (NAS).
//!
//! Packed registration, radio, network selection and measurement fields.
//! Queries and similarly named indications use different tag maps.
//! Protocol reference: libqmi data/qmi-service-nas.json.
use crate::radio::{Empty, Short, Supported, Transaction, fields, methods, notices, structure};
pub mod cell;
pub mod operator;
pub mod selection;
pub mod serving;
pub mod signal;
pub mod subscription;
pub mod system;

/// QRTR network access service.
pub const SERVICE: u32 = 3;
/// Successful registration.
pub const REGISTERED: u8 = 1;
/// Attached service domain.
pub const ATTACHED: u8 = 1;
/// LTE radio interface code.
pub const LTE: i8 = 8;
/// 5G NR radio interface code.
pub const NR: i8 = 12;

structure! {
    /// Numeric public land mobile network.
    #[derive(Debug, PartialEq, Eq)]
    Plmn {
        mcc: u16 => "Mobile country code.",
        mnc: u16 => "Mobile network code.",
    }
}

structure! {
    /// Network code width.
    #[derive(Debug, PartialEq, Eq)]
    Digits {
        plmn: Plmn => "Country and network.",
        three: bool => "Mobile network code has a third digit.",
    }
}

structure! {
    /// Public network and broadcast description.
    #[derive(Debug)]
    Network<'a> {
        plmn: Plmn => "Country and network.",
        name: Short<'a> => "Service description.",
    }
}

structure! {
    /// CDMA network identifiers.
    #[derive(Debug, PartialEq, Eq)]
    CdmaId {
        sid: u16 => "System identifier.",
        nid: u16 => "Network identifier.",
    }
}

structure! {
    /// Base station identity and position.
    #[derive(Debug, PartialEq, Eq)]
    Base {
        id: u16 => "Base station identifier.",
        latitude: i32 => "Latitude.",
        longitude: i32 => "Longitude.",
    }
}

structure! {
    /// Service domain call barring.
    #[derive(Debug, PartialEq, Eq)]
    Barring {
        cs: i32 => "Circuit-switched status.",
        ps: i32 => "Packet-switched status.",
    }
}

structure! {
    /// Registration rejection event selection.
    #[derive(Debug)]
    RejectEvents {
        enabled: bool => "Report rejection.",
        suppress: bool => "Suppress accompanying system information.",
    }
}

fields! {
    /// Service indication selection.
    #[derive(Debug, Default)]
    Indications {
        required {}
        optional {
            0x10 selection: bool => "System selection preference.",
            0x12 ddtm: bool => "Data dedicated transmission mode.",
            0x13 serving: bool => "Serving system.",
            0x14 standby: bool => "Dual standby preference.",
            0x15 subscription: bool => "Subscription information.",
            0x17 time: bool => "Network time.",
            0x18 system: bool => "System information.",
            0x19 signal: bool => "Signal measurements.",
            0x1a error: bool => "Error rate.",
            0x1b uati: bool => "New HDR temporary identity.",
            0x1c hdr: bool => "HDR session closure.",
            0x1d roaming: bool => "Managed roaming.",
            0x1e names: bool => "Current network name.",
            0x1f embms: bool => "Multimedia broadcast status.",
            0x20 band: bool => "Radio frequency information.",
            0x21 reject: RejectEvents => "Network rejection options.",
            0x22 operator: bool => "Operator name records.",
            0x23 manual: bool => "Manual PLMN selection restriction.",
            0x24 rtre: bool => "Runtime card selection.",
            0x25 ims: bool => "IMS service preferences.",
            0x26 emergency: bool => "Emergency mode readiness.",
            0x27 sib16: bool => "LTE broadcast time.",
        }
    }
}

fields! {
    /// Network registration refusal.
    #[derive(Debug, PartialEq, Eq)]
    Rejection {
        required {
            0x01 radio: u8 => "Affected radio interface.",
            0x02 domain: u8 => "Affected service domain.",
            0x03 cause: u8 => "Rejection cause.",
        }
        optional {
            0x10 network: Digits => "Affected public network.",
            0x11 group: u32 => "Closed subscriber group.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Reset this NAS client.
    Reset 0x0000 (Empty => Empty)
    /// Abort a service operation.
    Abort 0x0001 (Transaction => Empty)
    /// Configure radio event reporting.
    Configure 0x0002 (signal::Selection<'a> => Empty)
    /// Select network service indications.
    Register 0x0003 (Indications => Empty)
    /// Get supported NAS messages.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Query received signal levels.
    GetStrength 0x0020 (signal::Request => signal::Strengths<'a>)
    /// Discover visible networks.
    Scan 0x0021 (selection::Scan => selection::Networks<'a>)
    /// Initiate automatic or manual registration.
    RegisterNetwork 0x0022 (selection::Registration => Empty)
    /// Attach to or detach from packet service.
    Attach 0x0023 (selection::Attach => Empty)
    /// Read current registration and access technology.
    GetServing 0x0024 (Empty => serving::Current<'a>)
    /// Query home provider.
    GetHome 0x0025 (Empty => operator::Home<'a>)
    /// Get preferred networks.
    GetPreferred 0x0026 (Empty => selection::Preferred<'a>)
    /// Write preferred networks.
    SetPreferred 0x0027 (selection::Preferences<'a> => Empty)
    /// Select legacy access technology.
    SetTechnology 0x002a (selection::Technology => Empty)
    /// Read current and persistent access technology.
    GetTechnology 0x002b (Empty => selection::Technologies)
    /// Read active radio bands.
    GetBands 0x0031 (Empty => signal::Bands<'a>)
    /// Apply system selection preferences.
    SetSelection 0x0033 (selection::Set<'a> => Empty)
    /// Query system selection.
    GetSelection 0x0034 (Empty => selection::Current<'a>)
    /// Read operator information.
    GetOperator 0x0039 (Empty => operator::Names<'a>)
    /// Read serving and neighboring cell measurements.
    GetCells 0x0043 (Empty => cell::Location<'a>)
    /// Resolve a PLMN.
    GetName 0x0044 (operator::Query => operator::Response<'a>)
    /// Read registration status per radio interface.
    GetSystem 0x004d (Empty => system::Info)
    /// Read radio signal measurements.
    GetSignal 0x004f (Empty => signal::Info)
    /// Select signal reporting thresholds.
    SetSignal 0x0050 (signal::Thresholds<'a> => Empty)
    /// Set per-technology reporting parameters.
    SetSignalV2 0x006c (signal::ThresholdsV2<'a> => Empty)
    /// Read transmit and receive chain measurements.
    GetChains 0x005a (signal::Radio => signal::Chains)
    /// Read CDMA pilot measurements.
    GetCdmaPosition 0x0065 (Empty => cell::Position<'a>)
    /// Force a new network search.
    Search 0x0067 (Empty => Empty)
    /// Read network time.
    GetTime 0x007d (Empty => serving::Times)
    /// Begin a scan with incremental results.
    IncrementalScan 0x0085 (selection::Scan => Empty)
    /// Read discontinuous reception settings.
    GetDrx 0x0089 (Empty => signal::Drx)
    /// Read LTE carrier aggregation.
    GetAggregation 0x00ac (Empty => cell::Aggregation<'a>)
    /// Read E-UTRA and NR dual connectivity settings.
    GetEndc 0x00e8 (Empty => cell::Dual)
}

notices! { SERVICE, 'a;
    /// Selected radio events.
    Event 0x0002 (signal::Event<'a>)
    /// Serving network update.
    ServingChanged 0x0024 (serving::Update<'a>)
    /// Operator name update.
    OperatorChanged 0x003a (operator::Names<'a>)
    /// Network time update.
    TimeChanged 0x004c (serving::Time)
    /// System information update.
    SystemChanged 0x004e (system::Update)
    /// Radio signal update.
    SignalChanged 0x0051 (signal::Info)
    /// Registration rejected by the network.
    Rejected 0x0068 (Rejection)
    /// Incremental network scan results.
    ScanResult 0x0085 (selection::Results<'a>)
}
