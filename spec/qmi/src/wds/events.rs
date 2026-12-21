//! Event selection and periodic data reports.
use super::runtime::Bearer;
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

structure! {
    /// Periodic statistics request.
    #[derive(Debug)]
    Periodic {
        seconds: u8 => "Reporting period in seconds, zero disables.",
        indicators: i32 => "Statistics selection mask.",
    }
}

fields! {
    /// Event subscriptions.
    #[derive(Debug, Default)]
    Selection {
        required {}
        optional {
            0x10 rates: bool => "Channel rate reports.",
            0x11 statistics: Periodic => "Interval and counter mask.",
            0x12 technology: bool => "Legacy bearer changes.",
            0x13 dormancy: bool => "Dormancy transitions.",
            0x14 mip: bool => "Mobile IP changes.",
            0x15 bearer: bool => "Detailed bearer changes.",
            0x17 call: bool => "Call state transitions.",
            0x18 preferred: bool => "Preferred network changes.",
            0x19 evdo: bool => "EV-DO page monitor changes.",
            0x1a systems: bool => "Available data networks.",
            0x1b flow: bool => "Uplink flow control.",
            0x1c limited: bool => "Limited data status.",
            0x1d filters: bool => "PDN filter removals.",
            0x1e extended: bool => "Extended bearer changes.",
        }
    }
}

structure! {
    /// Reported link rates.
    #[derive(Debug)]
    Rates {
        tx: i32 => "Uplink bits per second.",
        rx: i32 => "Downlink bits per second.",
    }
}

structure! {
    /// Data call classification.
    #[derive(Debug)]
    Call {
        kind: u8 => "Type of data call.",
        tethered: u8 => "Tethering mode.",
    }
}

structure! {
    /// EV-DO paging.
    #[derive(Debug)]
    Period {
        change: u8 => "Monitor period change.",
        long_sleep: bool => "Long sleep requested.",
    }
}

structure! {
    /// Data network list.
    #[derive(Debug)]
    Systems<'a> {
        preferred: u8 => "Preferred family.",
        networks: Sequence<'a, Bearer> => "Available networks in priority order.",
    }
}

structure! {
    /// Extended bearer technology.
    #[derive(Debug)]
    Extended {
        bearer: u32 => "Data bearer class.",
        radio: u32 => "Radio access technology.",
        gpp: u16 => "3GPP technology mask.",
        reserved: u8 => "Reserved octet.",
        gpp2: u16 => "3GPP2 technology mask.",
        tail: [u8; 3] => "Reserved suffix.",
    }
}

fields! {
    /// Selected service events.
    #[derive(Debug, Default)]
    Report<'a> {
        required {}
        optional {
            0x10 tx_packets: u32 => "Successful transmissions.",
            0x11 rx_packets: u32 => "Successful receptions.",
            0x12 tx_errors: u32 => "Transmission errors.",
            0x13 rx_errors: u32 => "Receive errors.",
            0x14 tx_overflows: u32 => "Transmit overflows.",
            0x15 rx_overflows: u32 => "Receive overflows.",
            0x16 rates: Rates => "Current channel rates.",
            0x17 technology: i8 => "Legacy bearer type.",
            0x18 dormancy: u8 => "Dormancy status.",
            0x19 tx_bytes: u64 => "Bytes transmitted successfully.",
            0x1a rx_bytes: u64 => "Bytes received successfully.",
            0x1b mip: u8 => "Mobile IP status.",
            0x1d bearer: Bearer => "Current bearer.",
            0x1f status: u8 => "Data call status.",
            0x20 preferred: u32 => "Preferred data network.",
            0x22 call: Call => "Data call type.",
            0x23 evdo: Period => "EV-DO paging interval.",
            0x24 systems: Systems<'a> => "Available networks.",
            0x25 tx_drops: u32 => "Dropped transmit packets.",
            0x26 rx_drops: u32 => "Dropped receive packets.",
            0x27 flow: i8 => "Uplink flow control state.",
            0x28 family: u32 => "Call address family.",
            0x29 removed: Sequence<'a, u32> => "Removed PDN filter handles.",
            0x2a extended: Extended => "Extended bearer description.",
        }
    }
}
