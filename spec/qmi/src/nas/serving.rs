//! Serving network registration and radio time.
use super::{Barring, Base, CdmaId, Digits, Network};
use crate::{
    packed::Sequence,
    radio::{Short, fields, structure},
};

structure! {
    /// Serving system.
    #[derive(Debug)]
    Status<'a> {
        registration: u8 => "Registration state.",
        cs: u8 => "Circuit attachment.",
        ps: u8 => "Packet attachment.",
        network: u8 => "Selected network family.",
        radios: Sequence<'a, i8> => "Active radio interfaces.",
    }
}

structure! {
    /// Radio interface roaming state.
    #[derive(Debug)]
    Roaming {
        radio: u8 => "Radio code.",
        value: u8 => "Roaming indicator.",
    }
}

structure! {
    /// CDMA local time.
    #[derive(Debug)]
    CdmaZone {
        leap: u8 => "Leap seconds.",
        offset: i8 => "Local offset.",
        daylight: u8 => "Daylight saving adjustment.",
    }
}

structure! {
    /// Extended service status.
    #[derive(Debug)]
    Detail {
        status: u8 => "Service status.",
        capability: u8 => "Service capability.",
        hdr: u8 => "HDR service.",
        hybrid: u8 => "HDR hybrid.",
        forbidden: u8 => "Forbidden service.",
    }
}

structure! {
    /// CDMA identification.
    #[derive(Debug)]
    Cdma {
        mcc: u16 => "Mobile country code.",
        digits: u8 => "IMSI digits eleven and twelve.",
    }
}

structure! {
    /// Universal time.
    #[derive(Debug, PartialEq, Eq)]
    Calendar {
        year: u16 => "Calendar year.",
        month: u8 => "Month of year.",
        day: u8 => "Day of month.",
        hour: u8 => "Hour.",
        minute: u8 => "Minute.",
        second: u8 => "Second.",
    }
}

structure! {
    /// Serving system time.
    #[derive(Debug)]
    Local {
        utc: Calendar => "Universal time.",
        zone: u8 => "Local time zone code.",
    }
}

fields! {
    /// Serving system query response.
    #[derive(Debug)]
    Current<'a> {
        required {
            0x01 status: Status<'a> => "Registration and active technologies.",
        }
        optional {
            0x10 roaming: u8 => "Roaming indicator.",
            0x11 capabilities: Short<'a> => "Available packet services.",
            0x12 network: Network<'a> => "Serving network.",
            0x13 cdma: CdmaId => "CDMA identifiers.",
            0x14 base: Base => "Serving CDMA base station.",
            0x15 indicators: Sequence<'a, Roaming> => "Per-interface roaming status.",
            0x16 default_roaming: u8 => "Default roaming indicator.",
            0x17 cdma_zone: CdmaZone => "CDMA time zone.",
            0x18 revision: u8 => "CDMA protocol revision.",
            0x1a offset: i8 => "Local time offset in quarter hours.",
            0x1b daylight: u8 => "Daylight saving adjustment.",
            0x1c lac: u16 => "Location area code.",
            0x1d cell: u32 => "Cell identifier.",
            0x1e concurrent: u8 => "CDMA concurrent service.",
            0x1f prl: u8 => "CDMA roaming list indication.",
            0x20 dtm: u8 => "Dual transfer support.",
            0x21 service: Detail => "Detailed service status.",
            0x22 cdma_info: Cdma => "CDMA country and IMSI digits.",
            0x23 personality: u8 => "HDR personality.",
            0x24 tac: u16 => "LTE tracking area code.",
            0x25 barring: Barring => "Call barring status.",
            0x26 scrambling: u16 => "UMTS primary scrambling code.",
            0x27 digits: Digits => "Mobile network code width.",
            0x29 source: u32 => "Network name source.",
        }
    }
}

fields! {
    /// Serving system indication.
    #[derive(Debug)]
    Update<'a> {
        required {
            0x01 status: Status<'a> => "Registration and active technologies.",
        }
        optional {
            0x10 roaming: u8 => "Roaming indicator.",
            0x11 capabilities: Short<'a> => "Available packet services.",
            0x12 network: Network<'a> => "Serving network.",
            0x13 cdma: CdmaId => "CDMA identifiers.",
            0x14 base: Base => "Serving CDMA base station.",
            0x15 indicators: Sequence<'a, Roaming> => "Per-interface roaming status.",
            0x16 default_roaming: u8 => "Default roaming indicator.",
            0x17 cdma_zone: CdmaZone => "CDMA time zone.",
            0x18 revision: u8 => "CDMA protocol revision.",
            0x19 names: i8 => "PLMN name indication.",
            0x1a offset: i8 => "Local time offset in quarter hours.",
            0x1b daylight: u8 => "Daylight saving adjustment.",
            0x1c time: Local => "Universal time and time zone.",
            0x1d lac: u16 => "Location area code.",
            0x1e cell: u32 => "Cell identifier.",
            0x1f concurrent: u8 => "CDMA concurrent service.",
            0x20 prl: u8 => "CDMA roaming list indication.",
            0x21 dtm: u8 => "Dual transfer support.",
            0x22 service: Detail => "Detailed service status.",
            0x23 cdma_info: Cdma => "CDMA country and IMSI digits.",
            0x24 personality: u8 => "HDR personality.",
            0x25 tac: u16 => "LTE tracking area code.",
            0x26 barring: Barring => "Call barring status.",
            0x27 unchanged: u8 => "Unchanged PLMN flag.",
            0x28 scrambling: u16 => "UMTS primary scrambling code.",
            0x29 digits: Digits => "Mobile network code width.",
            0x2b source: u32 => "Network name source.",
        }
    }
}

structure! {
    /// Universal time with weekday.
    #[derive(Debug, PartialEq, Eq)]
    Utc {
        date: Calendar => "Calendar fields.",
        weekday: u8 => "Day of week.",
    }
}

structure! {
    /// Radio network clock.
    #[derive(Debug, PartialEq, Eq)]
    Clock {
        utc: Utc => "Universal time.",
        offset: i8 => "Local time offset in quarter hours.",
        daylight: u8 => "Daylight saving adjustment.",
        radio: i8 => "Reporting radio interface.",
    }
}

fields! {
    /// Network time notification.
    #[derive(Debug)]
    Time {
        required { 0x01 utc: Utc => "Universal time." }
        optional {
            0x10 offset: i8 => "Local time offset in quarter hours.",
            0x11 daylight: u8 => "Daylight saving adjustment.",
            0x12 radio: i8 => "Reporting radio interface.",
        }
    }
}

fields! {
    /// Time query response.
    #[derive(Debug, Default)]
    Times {
        required {}
        optional {
            0x10 cdma: Clock => "CDMA network time.",
            0x11 gpp: Clock => "3GPP network time.",
        }
    }
}
