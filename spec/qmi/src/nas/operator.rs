//! Public network identifiers and encoded operator names.
use super::{CdmaId, Network, Plmn};
use crate::{
    packed::Sequence,
    radio::{Short, Wide, fields, structure},
};

structure! {
    /// 3GPP2 home network.
    #[derive(Debug)]
    Extended<'a> {
        plmn: Plmn => "Country and network.",
        display: u8 => "Name display rule.",
        encoding: u8 => "Name encoding.",
        name: Short<'a> => "Encoded description.",
    }
}

structure! {
    /// 3GPP home network code.
    #[derive(Debug)]
    Width {
        gpp: bool => "3GPP home network present.",
        three: bool => "Mobile network code has a third digit.",
    }
}

fields! {
    /// Provisioned home network.
    #[derive(Debug)]
    Home<'a> {
        required { 0x01 network: Network<'a> => "Home network and description." }
        optional {
            0x10 cdma: CdmaId => "CDMA identifiers.",
            0x11 extended: Extended<'a> => "Extended provider description.",
            0x12 width: Width => "Network code width.",
            0x13 source: u32 => "Network name source.",
        }
    }
}

structure! {
    /// Service provider name.
    #[derive(Debug)]
    Provider<'a> {
        display: u8 => "Name display condition.",
        name: Short<'a> => "Provider name.",
    }
}

structure! {
    /// Operator network list entry.
    #[derive(Debug)]
    Record {
        mcc: [u8; 3] => "Country code digits.",
        mnc: [u8; 3] => "Network code digits.",
        first: u16 => "First location area.",
        last: u16 => "Last location area.",
        index: u8 => "Network name record number.",
    }
}

structure! {
    /// Encoded network name pair.
    #[derive(Debug)]
    Description<'a> {
        encoding: u8 => "Character set.",
        country: u8 => "Country initials flag.",
        long_spare: u8 => "Spare bits in long name.",
        short_spare: u8 => "Spare bits in short name.",
        long: Short<'a> => "Long operator name.",
        short: Short<'a> => "Short operator name.",
    }
}

fields! {
    /// Operator and service provider names.
    #[derive(Debug, Default)]
    Names<'a> {
        required {}
        optional {
            0x10 provider: Provider<'a> => "Service provider name.",
            0x11 networks: Wide<'a, Record> => "Operator PLMN list.",
            0x12 names: Sequence<'a, Description<'a>> => "Name records.",
            0x13 operator: &'a [u8] => "Operator display string.",
            0x14 nitz: Description<'a> => "Network identity and time zone name.",
        }
    }
}

fields! {
    /// PLMN name resolution.
    #[derive(Debug)]
    Query {
        required { 0x01 plmn: Plmn => "Network to resolve." }
        optional {
            0x10 suppress: bool => "Suppress SIM errors.",
            0x11 three: bool => "Mobile network code has a third digit.",
            0x12 always: bool => "Return a PLMN name even without a preferred match.",
            0x13 fixed: bool => "Use static tables only.",
            0x14 group: u32 => "Closed subscriber group.",
            0x15 radio: u8 => "Radio technology.",
            0x16 full: bool => "Request all name data.",
        }
    }
}

structure! {
    /// One encoded network name.
    #[derive(Debug)]
    Text<'a> {
        encoding: u8 => "Character set.",
        country: u8 => "Country initials flag.",
        spare: u8 => "Spare bits.",
        name: Short<'a> => "Encoded name.",
    }
}

structure! {
    /// Enhanced operator names.
    #[derive(Debug)]
    Enhanced<'a> {
        encoding: u8 => "Service provider character set.",
        provider: Short<'a> => "Service provider name.",
        short: Text<'a> => "Short network name.",
        long: Text<'a> => "Long network name.",
    }
}

structure! {
    /// Operator display bits.
    #[derive(Debug)]
    Display {
        provider: u32 => "Service provider name display.",
        network: u32 => "PLMN name display.",
    }
}

structure! {
    /// Name data in one language.
    #[derive(Debug)]
    Localized<'a> {
        long: Sequence<'a, u16> => "Long name code units.",
        short: Sequence<'a, u16> => "Short name code units.",
        language: u32 => "Language identifier.",
    }
}

fields! {
    /// Resolved operator names.
    #[derive(Debug, Default)]
    Response<'a> {
        required {}
        optional {
            0x10 enhanced: Enhanced<'a> => "Enhanced operator names.",
            0x11 display: Display => "Name display rules.",
            0x12 network: u32 => "Network information.",
            0x13 languages: Sequence<'a, Localized<'a>> => "Language-specific names.",
            0x14 extra: Sequence<'a, u16> => "Additional code units.",
            0x15 source: u32 => "Network name source.",
        }
    }
}
