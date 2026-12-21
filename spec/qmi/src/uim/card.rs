//! Card and physical slot inventory.
use crate::{
    packed::Sequence,
    radio::{Short, fields, structure},
};

/// Absent card.
pub const ABSENT: u8 = 0;
/// Inserted card.
pub const PRESENT: u8 = 1;
/// Card interface error.
pub const ERROR: u8 = 2;
/// No application is selected for this provisioning session.
pub const INVALID: u16 = 0xffff;
structure! {
    /// Authentication state for one card code.
    #[derive(Debug, PartialEq, Eq)]
    Pin {
        state: u8 => "Code state.",
        attempts: u8 => "Verification attempts remaining.",
        unblock: u8 => "Unblock attempts remaining.",
    }
}

structure! {
    /// One application.
    App<'a> {
        kind: u8 => "Application type.",
        state: u8 => "Initialization and authentication state.",
        personalization: u8 => "Personalization state.",
        feature: u8 => "Current personalization feature.",
        verify: u8 => "Personalization attempts remaining.",
        unblock: u8 => "Personalization unblock attempts remaining.",
        aid: Short<'a> => "Application identifier.",
        universal: bool => "Universal PIN replaces PIN1.",
        pin1: Pin => "First code state.",
        pin2: Pin => "Second code state.",
    }
}

structure! {
    /// One logical card.
    Card<'a> {
        state: u8 => "Insertion state.",
        pin: Pin => "Universal code state.",
        error: u8 => "Card error when present.",
        apps: Sequence<'a, App<'a>> => "Card applications.",
    }
}

structure! {
    /// Selected applications and card inventory.
    Inventory<'a> {
        primary: u16 => "Primary 3GPP provisioning index.",
        primary_1x: u16 => "Primary 1x provisioning index.",
        secondary: u16 => "Secondary 3GPP provisioning index.",
        secondary_1x: u16 => "Secondary 1x provisioning index.",
        cards: Sequence<'a, Card<'a>> => "Logical card records.",
    }
}

impl<'a> Inventory<'a> {
    /// Resolve a combined zero-based card and application index.
    pub fn application(self, index: u16) -> Option<App<'a>> {
        if index == INVALID {
            return None;
        }
        let [card, app] = index.to_be_bytes();
        self.cards
            .iter()
            .nth(usize::from(card))?
            .apps
            .iter()
            .nth(usize::from(app))
    }
}
fields! {
    /// Card status response and event.
    #[derive(Default)]
    Status<'a> {
        required {}
        optional {
            0x10 inventory: Inventory<'a> => "Applications and selected provisioning indices.",
        }
    }
}

structure! {
    /// Physical slot state.
    Physical<'a> {
        card: u32 => "Card presence or error.",
        state: u32 => "Active mapping indication.",
        logical: u8 => "Assigned logical slot.",
        iccid: Short<'a> => "Integrated circuit card identifier.",
    }
}

structure! {
    /// Physical card properties.
    Info<'a> {
        protocol: u32 => "Card protocol.",
        applications: u8 => "Valid application mask.",
        atr: Short<'a> => "Card answer to reset.",
        euicc: bool => "Embedded UICC.",
    }
}

fields! {
    /// Per-physical-slot arrays.
    #[derive(Default)]
    Slots<'a> {
        required {}
        optional {
            0x10 slots: Sequence<'a, Physical<'a>> => "Slot mapping and card identifiers.",
            0x11 info: Sequence<'a, Info<'a>> => "Card protocol and reset data.",
            0x12 eids: Sequence<'a, Short<'a>> => "Embedded card identifiers.",
        }
    }
}

fields! {
    /// Configuration selector.
    #[derive(Debug, Default)]
    Query {
        required {}
        optional { 0x10 mask: u32 => "Configuration groups to query." }
    }
}

structure! {
    /// Personalization status.
    #[derive(Debug)]
    Feature {
        feature: u8 => "Feature identifier.",
        verify: u8 => "Verification attempts left.",
        unblock: u8 => "Unblock attempts left.",
    }
}

fields! {
    /// Subscriber module settings.
    #[derive(Debug, Default)]
    Configuration<'a> {
        required {}
        optional {
            0x10 automatic: bool => "Automatic application selection.",
            0x11 features: Sequence<'a, Feature> => "Personalization feature states.",
            0x12 halted: bool => "Subscription halted.",
            0x13 others: Sequence<'a, Sequence<'a, Feature>> => "Per-slot feature states.",
        }
    }
}
