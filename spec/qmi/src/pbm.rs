//! Phonebook manager (PBM) capabilities and emergency number sources.
//! Number data belongs to the host dialer and is never interpreted here.
//!
//! Protocol reference: libqmi data/qmi-service-pbm.json.
use crate::{
    packed::Sequence,
    radio::{Empty, Short, fields, methods, structure},
};
pub mod records;
/// QRTR phonebook management.
pub const SERVICE: u32 = 0x0c;

fields! {
    /// Phonebook subscription.
    #[derive(Debug, PartialEq, Eq)]
    Registration {
        required { 0x01 mask: u32 => "Requested event groups." }
        optional {}
    }
}

fields! {
    /// Accepted subscriptions.
    #[derive(Debug, Default)]
    Registered {
        required {}
        optional { 0x10 mask: u32 => "Active event groups." }
    }
}

structure! {
    /// Phonebook selection.
    #[derive(Debug, PartialEq, Eq)]
    Phonebook {
        session: u8 => "Card session.",
        kind: u16 => "Phonebook type.",
    }
}

fields! {
    /// Phonebook capability query.
    #[derive(Debug)]
    Query {
        required { 0x01 phonebook: Phonebook => "Selected phonebook." }
        optional {}
    }
}

structure! {
    /// Phonebook capacity.
    #[derive(Debug)]
    Capacity {
        kind: u16 => "Phonebook type.",
        used: u16 => "Occupied records.",
        max: u16 => "Record count.",
        number: u8 => "Maximum number length.",
        name: u8 => "Maximum name length.",
    }
}

structure! {
    /// One phonebook capability.
    #[derive(Debug)]
    Basic {
        session: u8 => "Card session.",
        capacity: Capacity => "Record capacity.",
    }
}

structure! {
    /// Count and length limits.
    #[derive(Debug)]
    Limit {
        count: u8 => "Maximum count.",
        length: u8 => "Maximum length.",
    }
}

structure! {
    /// Additional number capability.
    #[derive(Debug)]
    Additional {
        limit: Limit => "Number limits.",
        label: u8 => "Maximum label length.",
    }
}

structure! {
    /// Alphanumeric string capacity.
    #[derive(Debug)]
    Alpha {
        max: u8 => "Maximum record count.",
        used: u8 => "Used record count.",
        length: u8 => "Maximum string length.",
    }
}

fields! {
    /// One phonebook response.
    #[derive(Debug, Default)]
    Capabilities {
        required {}
        optional {
            0x10 basic: Basic => "Phonebook capacity.",
            0x11 groups: Limit => "Group count and name limit.",
            0x12 additional: Additional => "Additional numbers.",
            0x13 email: Limit => "Email addresses.",
            0x14 second: u8 => "Maximum second name length.",
            0x15 hidden: bool => "Hidden record support.",
            0x16 group_tags: Alpha => "Group labels.",
            0x17 number_tags: Alpha => "Additional number labels.",
        }
    }
}

structure! {
    /// One card session's phonebooks.
    #[derive(Debug)]
    Books<'a> {
        session: u8 => "Card session.",
        books: Sequence<'a, Capacity> => "Phonebook capacities.",
    }
}

structure! {
    /// One session's limits.
    #[derive(Debug)]
    SessionLimit {
        session: u8 => "Card session.",
        limit: Limit => "Count and length limits.",
    }
}

structure! {
    /// One session's additional numbers.
    #[derive(Debug)]
    Numbers {
        session: u8 => "Card session.",
        additional: Additional => "Additional number support.",
    }
}

structure! {
    /// One session attribute.
    #[derive(Debug)]
    Property {
        session: u8 => "Card session.",
        value: u8 => "Attribute value.",
    }
}

structure! {
    /// One session's record labels.
    #[derive(Debug)]
    Labels {
        session: u8 => "Card session.",
        labels: Alpha => "Alphanumeric record limits.",
    }
}

fields! {
    /// All session capabilities.
    #[derive(Debug, Default)]
    All<'a> {
        required {}
        optional {
            0x10 books: Sequence<'a, Books<'a>> => "Record capacities.",
            0x11 groups: Sequence<'a, SessionLimit> => "Group limits.",
            0x12 additional: Sequence<'a, Numbers> => "Additional numbers.",
            0x13 email: Sequence<'a, SessionLimit> => "Email limits.",
            0x14 second: Sequence<'a, Property> => "Second name lengths.",
            0x15 hidden: Sequence<'a, Property> => "Hidden record support.",
            0x16 group_tags: Sequence<'a, Labels> => "Group label limits.",
            0x17 number_tags: Sequence<'a, Labels> => "Number label limits.",
        }
    }
}

structure! {
    /// Categorized network or card number.
    Number<'a> {
        flags: u8 => "Service categories.",
        digits: Short<'a> => "Number bytes.",
    }
}

structure! {
    /// Session-specific number list.
    Directory<'a> {
        session: u8 => "Card session.",
        numbers: Sequence<'a, Number<'a>> => "Service numbers.",
    }
}

fields! {
    /// Number sources supplied by the service.
    #[derive(Default)]
    Emergency<'a> {
        required {}
        optional {
            0x10 fixed: Sequence<'a, Short<'a>> => "Device entries.",
            0x11 saved: Sequence<'a, Short<'a>> => "Nonvolatile entries.",
            0x12 cards: Sequence<'a, Directory<'a>> => "Card-provided directories.",
            0x13 networks: Sequence<'a, Directory<'a>> => "Network-provided directories.",
            0x14 extra_fixed: Sequence<'a, Short<'a>> => "Additional device entries.",
            0x15 extra_saved: Sequence<'a, Short<'a>> => "Additional nonvolatile entries.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Subscribe to phonebook events.
    Register 0x0001 (Registration => Registered)
    /// Query one phonebook.
    GetCapabilities 0x0002 (Query => Capabilities)
    /// Query phonebooks across sessions.
    GetAll 0x0003 (Empty => All<'a>)
    /// Read emergency number directories.
    GetEmergency 0x000e (Empty => Emergency<'a>)
}
