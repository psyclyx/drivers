//! Data system determination (DSD).
//!
//! Protocol reference: libqmi data/qmi-service-dsd.json.
use crate::{
    packed::Sequence,
    radio::{Empty, Short, fields, methods, notices, structure},
};
/// QRTR data system determination.
pub const SERVICE: u32 = 0x2a;

structure! {
    /// One available data system.
    #[derive(Debug,PartialEq,Eq)]
    System {
        technology: u32 => "Technology family.",
        rat: u32 => "Radio access technology.",
        options: u64 => "Service options.",
    }
}

fields! {
    /// Available data systems.
    #[derive(Debug, Default)]
    Systems<'a> {
        required {}
        optional {
            0x10 available: Sequence<'a, System> => "Data systems in preference order.",
        }
    }
}

fields! {
    /// Data system report selection.
    #[derive(Debug, Default)]
    Subscription {
        required {}
        optional { 0x11 enabled: bool => "Receive status changes." }
    }
}

fields! {
    /// Access point selector.
    #[derive(Debug, PartialEq, Eq)]
    ApnType {
        required { 0x01 kind: u32 => "Access point role." }
        optional {}
    }
}

fields! {
    /// Selected access point.
    #[derive(Debug, Default)]
    Apn<'a> {
        required {}
        optional { 0x10 name: &'a [u8] => "Access point name." }
    }
}

structure! {
    /// Access point association.
    #[derive(Debug)]
    Entry<'a> {
        name: Short<'a> => "Access point name.",
        kinds: u64 => "Access point type mask.",
    }
}

fields! {
    /// Access point assignment.
    #[derive(Debug)]
    Roles<'a> {
        required { 0x01 entry: Entry<'a> => "Access point and roles." }
        optional { 0x10 priority: u64 => "Preferred type mask." }
    }
}

methods! { SERVICE, 'a;
    /// Read available data systems.
    GetSystems 0x0024 (Empty => Systems<'a>)
    /// Select data status indications.
    Register 0x0025 (Subscription => Empty)
    /// Look up the access point for a type.
    GetApn 0x0033 (ApnType => Apn<'a>)
    /// Associate an access point with network roles.
    SetApn 0x0051 (Roles<'a> => Empty)
}

notices! { SERVICE, 'a;
    /// Available data systems changed.
    Changed 0x0026 (Systems<'a>)
}
