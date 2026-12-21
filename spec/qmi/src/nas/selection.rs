//! Network discovery, registration and system selection.
use super::{Digits, Plmn};
use crate::{
    packed::Sequence,
    radio::{Short, Wide, fields, structure},
};

/// Automatic network registration.
pub const AUTOMATIC: u8 = 1;
/// Manual network registration.
pub const MANUAL: u8 = 2;
/// A complete incremental scan.
pub const COMPLETE: u32 = 0;
/// More results will follow.
pub const PARTIAL: u32 = 1;
/// An aborted scan.
pub const ABORTED: u32 = 2;

structure! {
    /// Public network and access technology.
    #[derive(Debug, PartialEq, Eq)]
    Target {
        plmn: Plmn => "Country and network.",
        radio: i8 => "Access technology.",
    }
}

fields! {
    /// Network registration action.
    #[derive(Debug)]
    Registration {
        required { 0x01 action: u8 => "Automatic or manual." }
        optional {
            0x10 target: Target => "Manual selection.",
            0x11 duration: u8 => "Change duration.",
            0x12 three: bool => "Mobile network code includes a third digit.",
        }
    }
}

fields! {
    /// Packet service attachment.
    #[derive(Debug, Default)]
    Attach {
        required {}
        optional { 0x10 action: u8 => "Attach with one or detach with two." }
    }
}

fields! {
    /// Network scan parameters.
    #[derive(Debug, Default)]
    Scan {
        required {}
        optional { 0x10 types: u8 => "GSM, UMTS, LTE, TD-SCDMA and NR mask." }
    }
}

structure! {
    /// Discovered public network.
    #[derive(Debug)]
    Listed<'a> {
        plmn: Plmn => "Country and network.",
        status: u8 => "Network status bits.",
        name: Short<'a> => "Network description.",
    }
}

fields! {
    /// Network scan result.
    #[derive(Debug, Default)]
    Networks<'a> {
        required {}
        optional {
            0x10 listed: Wide<'a, Listed<'a>> => "Visible networks.",
            0x11 radios: Wide<'a, Target> => "Per-network radio technologies.",
            0x12 digits: Wide<'a, Digits> => "Network code widths.",
            0x13 result: u32 => "Scan result code.",
        }
    }
}

structure! {
    /// Incremental scan entry.
    #[derive(Debug)]
    Found<'a> {
        plmn: Plmn => "Country and network.",
        status: u8 => "Network status bits.",
        radio: i8 => "Access technology.",
        three: bool => "Mobile network code includes a third digit.",
        name: Short<'a> => "Network description.",
    }
}

fields! {
    /// Incremental scan report.
    #[derive(Debug)]
    Results<'a> {
        required { 0x01 status: u32 => "Complete, partial or aborted." }
        optional { 0x10 entries: Wide<'a, Found<'a>> => "Current results." }
    }
}

structure! {
    /// Preferred network.
    #[derive(Debug, PartialEq, Eq)]
    Entry {
        plmn: Plmn => "Country and network.",
        technologies: u16 => "Allowed radio access technologies.",
    }
}

fields! {
    /// Network preference lists.
    #[derive(Debug, Default)]
    Preferred<'a> {
        required {}
        optional {
            0x10 preferred: Wide<'a, Entry> => "Configured networks.",
            0x11 fixed: Wide<'a, Entry> => "Static entries.",
            0x12 digits: Sequence<'a, Digits> => "Configured code widths.",
            0x13 fixed_digits: Sequence<'a, Digits> => "Static code widths.",
        }
    }
}

fields! {
    /// Network preference update.
    #[derive(Debug, Default)]
    Preferences<'a> {
        required {}
        optional {
            0x10 preferred: Wide<'a, Entry> => "Configured networks.",
            0x11 digits: Sequence<'a, Digits> => "Code widths.",
            0x12 clear: bool => "Clear previous preferences.",
        }
    }
}

structure! {
    /// Legacy technology selection.
    #[derive(Debug, PartialEq, Eq)]
    Legacy {
        technologies: u16 => "Technology mask.",
        duration: u8 => "Change duration.",
    }
}

fields! {
    /// Technology preference request.
    #[derive(Debug, PartialEq, Eq)]
    Technology {
        required { 0x01 current: Legacy => "Preferred technology." }
        optional {}
    }
}

fields! {
    /// Technology preference response.
    #[derive(Debug)]
    Technologies {
        required { 0x01 active: Legacy => "Active selection." }
        optional { 0x10 persistent: u16 => "Saved technology mask." }
    }
}

structure! {
    /// Automatic or manual system selection.
    #[derive(Debug, PartialEq, Eq)]
    Choice {
        mode: u8 => "Selection mode.",
        plmn: Plmn => "Manual network.",
    }
}

fields! {
    /// System selection update.
    #[derive(Debug, Default)]
    Set<'a> {
        required {}
        optional {
            0x10 emergency: bool => "Emergency mode.",
            0x11 modes: u16 => "Enabled access technologies.",
            0x12 bands: u64 => "Legacy band selection.",
            0x13 prl: u16 => "Preferred roaming list preference.",
            0x14 roaming: u16 => "Roaming preference.",
            0x15 lte: u64 => "LTE band selection.",
            0x16 selection: Choice => "PLMN selection.",
            0x17 duration: u8 => "Change duration.",
            0x18 domain: u32 => "Service domain preference.",
            0x19 order: u32 => "GSM and WCDMA acquisition order.",
            0x1a three: bool => "Manual network code includes a third digit.",
            0x1d td: u64 => "TD-SCDMA band selection.",
            0x1e priority: Sequence<'a, i8> => "Radio acquisition order.",
            0x1f restriction: u32 => "Registration restriction.",
            0x21 usage: u32 => "Preferred device usage.",
            0x23 voice: u32 => "Voice domain preference.",
            0x24 extended: [u8; 32] => "Extended LTE band mask.",
            0x2f standalone: [u8; 64] => "Standalone NR band mask.",
            0x30 anchored: [u8; 64] => "Non-standalone NR band mask.",
        }
    }
}

fields! {
    /// Current system selection.
    #[derive(Debug, Default)]
    Current<'a> {
        required {}
        optional {
            0x10 emergency: bool => "Emergency mode.",
            0x11 modes: u16 => "Enabled access technologies.",
            0x12 bands: u64 => "Legacy band selection.",
            0x13 prl: u16 => "Preferred roaming list preference.",
            0x14 roaming: u16 => "Roaming preference.",
            0x15 lte: u64 => "LTE band selection.",
            0x16 mode: u8 => "PLMN selection mode.",
            0x18 domain: u32 => "Service domain preference.",
            0x19 order: u32 => "GSM and WCDMA acquisition order.",
            0x1a td: u64 => "TD-SCDMA band selection.",
            0x1b manual: Digits => "Manual network.",
            0x1c priority: Sequence<'a, i8> => "Radio acquisition order.",
            0x1d restriction: u32 => "Registration restriction.",
            0x1f usage: u32 => "Preferred device usage.",
            0x20 voice: u32 => "Voice domain preference.",
            0x22 disabled: u16 => "Disabled access technologies.",
            0x23 extended: [u8; 32] => "Extended LTE band mask.",
            0x2c standalone: [u8; 64] => "Standalone NR band mask.",
            0x2d anchored: [u8; 64] => "Non-standalone NR band mask.",
        }
    }
}

/// Test a one-based band number in an extended LTE or NR band mask.
pub fn contains(mask: &[u8], band: u16) -> bool {
    let Some(index) = band.checked_sub(1) else {
        return false;
    };
    mask.get(usize::from(index / 8))
        .is_some_and(|v| v & (1 << (index % 8)) != 0)
}
