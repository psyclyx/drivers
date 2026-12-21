//! Cell measurements and carrier aggregation. PLMN and tracking area
//! octets retain wire order. IEEE values are their unmodified bit patterns.
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

structure! {
    /// GSM cell identity.
    #[derive(Debug, PartialEq, Eq)]
    Geran {
        cell: u32 => "Cell identifier.",
        plmn: [u8; 3] => "Public network code.",
        lac: u16 => "Location area.",
        channel: u16 => "Radio channel.",
        base: u8 => "Base station identity code.",
    }
}

structure! {
    /// GSM neighbor measurement.
    #[derive(Debug, PartialEq, Eq)]
    Neighbor {
        id: Geran => "Cell identity.",
        rx: u16 => "Receive level.",
    }
}

structure! {
    /// Serving GSM cell and neighbors.
    #[derive(Debug)]
    Gsm<'a> {
        serving: Geran => "Serving cell.",
        advance: u32 => "Timing advance.",
        rx: u16 => "Receive level.",
        neighbors: Sequence<'a, Neighbor> => "Neighboring cells.",
    }
}

structure! {
    /// UTRA measurements.
    #[derive(Debug, PartialEq, Eq)]
    Utra {
        channel: u16 => "Radio channel.",
        scrambling: u16 => "Primary scrambling code.",
        rscp: i16 => "Received code power.",
        ecio: i16 => "Pilot energy ratio.",
    }
}

structure! {
    /// Neighboring GSM signal from UMTS.
    #[derive(Debug, PartialEq, Eq)]
    GeranLevel {
        channel: u16 => "Radio channel.",
        network: u8 => "Network color code.",
        base: u8 => "Base station color code.",
        rssi: i16 => "Received strength.",
    }
}

structure! {
    /// Serving UMTS cell and neighbors.
    #[derive(Debug)]
    Umts<'a> {
        cell: u16 => "Cell identifier.",
        plmn: [u8; 3] => "Public network code.",
        lac: u16 => "Location area.",
        serving: Utra => "Serving measurements.",
        neighbors: Sequence<'a, Utra> => "Neighbor measurements.",
        gsm: Sequence<'a, GeranLevel> => "GSM neighbors.",
    }
}

structure! {
    /// Serving CDMA information.
    #[derive(Debug, PartialEq, Eq)]
    Cdma {
        sid: u16 => "System identifier.",
        nid: u16 => "Network identifier.",
        base: u16 => "Base station identifier.",
        pn: u16 => "Reference PN.",
        latitude: u32 => "Latitude.",
        longitude: u32 => "Longitude.",
    }
}

structure! {
    /// LTE cell measurement.
    #[derive(Debug, PartialEq, Eq)]
    Lte {
        physical: u16 => "Physical cell identifier.",
        rsrq: i16 => "Reference signal quality.",
        rsrp: i16 => "Reference signal power.",
        rssi: i16 => "Received strength.",
        selection: i16 => "Cell selection level.",
    }
}

structure! {
    /// Serving LTE frequency.
    #[derive(Debug)]
    Intra<'a> {
        idle: bool => "Idle state.",
        plmn: [u8; 3] => "Public network code.",
        tac: u16 => "Tracking area code.",
        global: u32 => "Global cell identifier.",
        channel: u16 => "E-UTRA radio channel.",
        serving: u16 => "Serving physical cell.",
        priority: u8 => "Reselection priority.",
        non_intra: u8 => "Inter-frequency search threshold.",
        low: u8 => "Low serving threshold.",
        intra: u8 => "Intra-frequency search threshold.",
        cells: Sequence<'a, Lte> => "Measured cells.",
    }
}

structure! {
    /// Another LTE frequency.
    #[derive(Debug)]
    Carrier<'a> {
        channel: u16 => "E-UTRA radio channel.",
        low: u8 => "Low selection threshold.",
        high: u8 => "High selection threshold.",
        priority: u8 => "Reselection priority.",
        cells: Sequence<'a, Lte> => "Measured cells.",
    }
}

structure! {
    /// Other LTE carriers.
    #[derive(Debug)]
    Inter<'a> {
        idle: bool => "Idle state.",
        carriers: Sequence<'a, Carrier<'a>> => "Measured frequencies.",
    }
}

structure! {
    /// GSM measurements from LTE.
    #[derive(Debug, PartialEq, Eq)]
    GsmLevel {
        channel: u16 => "Radio channel.",
        band_1900: bool => "PCS frequency band.",
        identified: bool => "Cell identifier valid.",
        base: u8 => "Base station identity code.",
        rssi: i16 => "Received strength.",
        selection: i16 => "Cell selection level.",
    }
}

structure! {
    /// GSM reselection frequency.
    #[derive(Debug)]
    GsmCarrier<'a> {
        priority: u8 => "Reselection priority.",
        high: u8 => "High reselection threshold.",
        low: u8 => "Low reselection threshold.",
        ncc: u8 => "Permitted network color codes.",
        cells: Sequence<'a, GsmLevel> => "Measured cells.",
    }
}

structure! {
    /// LTE neighbors on GSM.
    #[derive(Debug)]
    ToGsm<'a> {
        idle: bool => "Idle state.",
        carriers: Sequence<'a, GsmCarrier<'a>> => "Measured frequencies.",
    }
}

structure! {
    /// WCDMA neighbor pilot.
    #[derive(Debug, PartialEq, Eq)]
    Pilot {
        scrambling: u16 => "Primary scrambling code.",
        rscp: i16 => "Pilot received code power.",
        ecno: i16 => "Pilot energy ratio.",
        selection: i16 => "Cell selection level.",
    }
}

structure! {
    /// WCDMA reselection frequency.
    #[derive(Debug)]
    WcdmaCarrier<'a> {
        channel: u16 => "UTRA radio channel.",
        priority: u8 => "Reselection priority.",
        high: u16 => "High reselection threshold.",
        low: u16 => "Low reselection threshold.",
        cells: Sequence<'a, Pilot> => "Measured pilots.",
    }
}

structure! {
    /// LTE neighbors on WCDMA.
    #[derive(Debug)]
    ToWcdma<'a> {
        idle: bool => "Idle state.",
        carriers: Sequence<'a, WcdmaCarrier<'a>> => "Measured frequencies.",
    }
}

structure! {
    /// LTE neighbor from UMTS.
    #[derive(Debug, PartialEq, Eq)]
    Eutra {
        channel: u16 => "E-UTRA radio channel.",
        physical: u16 => "Physical cell identifier.",
        rsrp: u32 => "Reference signal power in IEEE binary32.",
        rsrq: u32 => "Reference signal quality in IEEE binary32.",
        selection: i16 => "Cell selection level.",
        tdd: bool => "Time division duplex.",
    }
}

structure! {
    /// UMTS neighbors on LTE.
    #[derive(Debug)]
    ToLte<'a> {
        state: u32 => "RRC state.",
        cells: Sequence<'a, Eutra> => "Measured cells.",
    }
}

structure! {
    /// NR cell information.
    #[derive(Debug, PartialEq, Eq)]
    Nr {
        plmn: [u8; 3] => "Public network code.",
        tac: [u8; 3] => "Tracking area code.",
        global: u64 => "Global cell identifier.",
        physical: u16 => "Physical cell identifier.",
        rsrq: i16 => "Reference signal quality.",
        rsrp: i16 => "Reference signal power.",
        snr: i16 => "Signal to noise ratio.",
    }
}

fields! {
    /// Serving and neighboring cells.
    #[derive(Debug, Default)]
    Location<'a> {
        required {}
        optional {
            0x10 gsm: Gsm<'a> => "GSM cells.",
            0x11 umts: Umts<'a> => "UMTS cells.",
            0x12 cdma: Cdma => "CDMA base station.",
            0x13 intra: Intra<'a> => "Serving LTE carrier.",
            0x14 inter: Inter<'a> => "Other LTE carriers.",
            0x15 to_gsm: ToGsm<'a> => "GSM neighbors from LTE.",
            0x16 to_wcdma: ToWcdma<'a> => "WCDMA neighbors from LTE.",
            0x17 cell: u32 => "Extended UMTS cell identifier.",
            0x18 to_lte: ToLte<'a> => "LTE neighbors from UMTS.",
            0x1e advance: u32 => "LTE timing advance.",
            0x2e channel: u32 => "NR channel number.",
            0x2f nr: Nr => "NR serving cell.",
        }
    }
}

structure! {
    /// CDMA pilot information.
    #[derive(Debug, PartialEq, Eq)]
    Station {
        kind: u32 => "Pilot type.",
        sid: u16 => "System identifier.",
        nid: u16 => "Network identifier.",
        base: u16 => "Base station identifier.",
        pn: u16 => "Pilot PN.",
        strength: u16 => "Pilot strength.",
        latitude: i32 => "Latitude.",
        longitude: i32 => "Longitude.",
        time: u64 => "GPS time in milliseconds.",
    }
}

structure! {
    /// CDMA base station list.
    #[derive(Debug)]
    Stations<'a> {
        idle: i8 => "Idle mode indication.",
        bases: Sequence<'a, Station> => "Measured stations.",
    }
}

fields! {
    /// CDMA location response.
    #[derive(Debug, Default)]
    Position<'a> {
        required {}
        optional { 0x10 info: Stations<'a> => "Pilot and location information." }
    }
}

structure! {
    /// Primary LTE carrier.
    #[derive(Debug, PartialEq, Eq)]
    Primary {
        physical: u16 => "Physical cell identifier.",
        channel: u16 => "Receive channel.",
        bandwidth: u32 => "Downlink bandwidth.",
        band: u16 => "LTE band.",
    }
}

structure! {
    /// Secondary LTE carrier.
    #[derive(Debug, PartialEq, Eq)]
    Secondary {
        cell: Primary => "Radio parameters.",
        state: u32 => "Carrier state.",
    }
}

structure! {
    /// Indexed carrier.
    #[derive(Debug, PartialEq, Eq)]
    Component {
        carrier: Secondary => "Secondary carrier.",
        index: u8 => "Carrier index.",
    }
}

fields! {
    /// LTE carrier aggregation.
    #[derive(Debug, Default)]
    Aggregation<'a> {
        required {}
        optional {
            0x11 bandwidth: u32 => "Downlink bandwidth.",
            0x12 secondary: Secondary => "Secondary cell.",
            0x13 primary: Primary => "Primary cell.",
            0x14 index: u8 => "Secondary cell index.",
            0x15 cells: Sequence<'a, Component> => "All secondary cells.",
        }
    }
}

fields! {
    /// Dual connectivity settings.
    #[derive(Debug, Default)]
    Dual {
        required {}
        optional {
            0x10 enabled: bool => "E-UTRA and NR dual connectivity enabled.",
            0x11 release: bool => "Immediate secondary group release.",
        }
    }
}
