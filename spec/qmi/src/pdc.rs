//! Persistent device configuration (PDC). Most operations return a
//! command acceptance followed by a token-bearing result indication.
//! The caller chooses any configuration and supplies all payload bytes.
//!
//! Protocol reference: libqmi data/qmi-service-pdc.json.
use crate::{
    packed::Sequence,
    radio::{Empty, Long, Short, fields, methods, notices, structure},
};
/// QRTR persistent device configuration service.
pub const SERVICE: u32 = 0x24;
/// Platform configuration.
pub const PLATFORM: u32 = 0;
/// Software configuration.
pub const SOFTWARE: u32 = 1;

fields! {
    /// Configuration subscriptions.
    #[derive(Debug, Default)]
    Indications {
        required {}
        optional {
            0x10 reports: bool => "Configuration changes.",
            0x11 refresh: bool => "Refresh events.",
        }
    }
}

structure! {
    /// Configuration identifier.
    #[derive(PartialEq, Eq)]
    Id<'a> {
        kind: u32 => "Configuration type.",
        id: Short<'a> => "Identifier bytes.",
    }
}

fields! {
    /// Configuration change.
    Change<'a> {
        required { 0x01 config: Id<'a> => "Configuration identifier." }
        optional {}
    }
}

fields! {
    /// Select a configuration category.
    #[derive(Debug)]
    Query {
        required { 0x01 kind: u32 => "Configuration type." }
        optional { 0x10 token: u32 => "Correlation token." }
    }
}

fields! {
    /// Target one configuration image.
    Select<'a> {
        required { 0x01 config: Id<'a> => "Configuration identifier." }
        optional { 0x10 token: u32 => "Correlation token." }
    }
}

fields! {
    /// Command acceptance.
    #[derive(Debug, Default)]
    Token {
        required {}
        optional { 0x10 token: u32 => "Correlation token." }
    }
}

fields! {
    /// Selected images.
    Selected<'a> {
        required { 0x01 result: u16 => "Service result code." }
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 active: Short<'a> => "Active identifier.",
            0x12 pending: Short<'a> => "Pending identifier.",
        }
    }
}

fields! {
    /// Configuration command result.
    #[derive(Debug)]
    Completion {
        required { 0x01 result: u16 => "Service result code." }
        optional { 0x10 token: u32 => "Correlation token." }
    }
}

fields! {
    /// Configuration list query.
    #[derive(Debug, Default)]
    Filter {
        required {}
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 kind: u32 => "Restrict to one type.",
        }
    }
}

fields! {
    /// Available configurations.
    List<'a> {
        required { 0x01 result: u16 => "Service result code." }
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 configs: Sequence<'a, Id<'a>> => "Configuration identifiers.",
        }
    }
}

fields! {
    /// Configuration deletion.
    Removal<'a> {
        required { 0x01 kind: u32 => "Configuration type." }
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 id: Short<'a> => "Restrict deletion to this identifier.",
        }
    }
}

structure! {
    /// One configuration transfer segment.
    Frame<'a> {
        config: Id<'a> => "Target configuration.",
        size: u32 => "Total image bytes.",
        data: Long<'a> => "Current segment.",
    }
}

fields! {
    /// Configuration transfer request.
    Upload<'a> {
        required { 0x01 frame: Frame<'a> => "Transfer segment." }
        optional { 0x10 token: u32 => "Correlation token." }
    }
}

fields! {
    /// Configuration transfer progress.
    #[derive(Debug)]
    Progress {
        required { 0x01 result: u16 => "Service result code." }
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 received: u32 => "Bytes received.",
            0x12 remaining: u32 => "Bytes still needed.",
            0x13 reset: u8 => "Frame reset indicator.",
        }
    }
}

fields! {
    /// Configuration metadata.
    #[derive(Debug)]
    Info<'a> {
        required { 0x01 result: u16 => "Service result code." }
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 size: u32 => "Total bytes.",
            0x12 description: Short<'a> => "Configuration description.",
            0x13 version: u32 => "Revision.",
        }
    }
}

fields! {
    /// Persistent storage capacity.
    #[derive(Debug, Default)]
    Limits {
        required {}
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 max: u64 => "Maximum size.",
            0x12 current: u64 => "Used bytes.",
        }
    }
}

fields! {
    /// Default configuration metadata.
    #[derive(Debug, Default)]
    Defaults<'a> {
        required {}
        optional {
            0x10 token: u32 => "Correlation token.",
            0x11 version: u32 => "Revision.",
            0x12 size: u32 => "Total bytes.",
            0x13 description: &'a [u8] => "Description.",
        }
    }
}

fields! {
    /// Configuration refresh event.
    #[derive(Debug)]
    Refresh {
        required { 0x01 event: u32 => "Refresh stage." }
        optional {
            0x10 subscription: u32 => "Subscription identifier.",
            0x11 slot: u32 => "Slot identifier.",
        }
    }
}

fields! {
    /// Storage limits reported after command acceptance.
    #[derive(Debug)]
    Capacity {
        required { 0x01 result: u16 => "QMI error code." }
        optional {
            0x10 token: u32 => "Operation identifier.",
            0x11 max: u64 => "Total bytes.",
            0x12 current: u64 => "Bytes in use.",
        }
    }
}

fields! {
    /// Default metadata reported after command acceptance.
    DefaultConfig<'a> {
        required { 0x01 result: u16 => "QMI error code." }
        optional {
            0x10 token: u32 => "Operation identifier.",
            0x11 version: u32 => "Version.",
            0x12 size: u32 => "Size in bytes.",
            0x13 description: Short<'a> => "Description.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Reset this configuration client.
    Reset 0x0000 (Empty => Empty)
    /// Configure event reporting.
    Register 0x0020 (Indications => Empty)
    /// Query selected configurations.
    GetSelected 0x0022 (Query => Token)
    /// Select an image.
    SetSelected 0x0023 (Select<'a> => Token)
    /// Request a configuration directory.
    ListConfigs 0x0024 (Filter => Empty)
    /// Remove a configuration.
    Delete 0x0025 (Removal<'a> => Token)
    /// Supply one segment.
    Load 0x0026 (Upload<'a> => Token)
    /// Activate the selected configuration.
    Activate 0x0027 (Query => Token)
    /// Request configuration metadata.
    GetInfo 0x0028 (Select<'a> => Empty)
    /// Query persistent storage limits.
    GetLimits 0x0029 (Query => Limits)
    /// Read default metadata.
    GetDefaults 0x002a (Query => Defaults<'a>)
    /// Deactivate the current configuration.
    Deactivate 0x002b (Query => Token)
}

notices! { SERVICE, 'a;
    /// Active image changed.
    Changed 0x0021 (Change<'a>)
    /// Selection query result.
    Selection 0x0022 (Selected<'a>)
    /// Selection command result.
    SelectionDone 0x0023 (Completion)
    /// Configuration list.
    Directory 0x0024 (List<'a>)
    /// Deletion result.
    Deleted 0x0025 (Completion)
    /// Transfer acknowledgement.
    Loaded 0x0026 (Progress)
    /// Activation result.
    Activated 0x0027 (Completion)
    /// Configuration metadata.
    Metadata 0x0028 (Info<'a>)
    /// Storage limits.
    Storage 0x0029 (Capacity)
    /// Default configuration metadata.
    DefaultInfo 0x002a (DefaultConfig<'a>)
    /// Deactivation result.
    Deactivated 0x002b (Completion)
    /// Refresh operation.
    Refreshed 0x002f (Refresh)
}
