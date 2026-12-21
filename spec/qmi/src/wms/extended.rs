//! Subscription, SMS service center, storage, radio and deferred
//! transmission operations. Wire reference: GobiConnectionMgmtAPIStructs.h.
use super::{
    BroadcastState, Cause, CdmaError, Center, Dedicated, GsmError, Mode, Pdu, Receipt,
    Registration, SERVICE, Source,
};
use crate::{
    packed::Sequence,
    radio::{Empty, Short, Wide, fields, methods, notices, structure},
};
structure! {
    /// Outgoing message control.
    Control<'a> {
        kind: u32 => "Control action.",
        alpha: Short<'a> => "Alpha identifier.",
    }
}

structure! {
    /// CDMA broadcast subscription.
    #[derive(Debug, PartialEq, Eq)]
    Category {
        category: u16 => "Service category.",
        language: u16 => "Language.",
        selected: bool => "Enabled.",
    }
}

structure! {
    /// CDMA broadcast configuration.
    #[derive(Debug)]
    CdmaState<'a> {
        enabled: bool => "CDMA broadcast enabled.",
        categories: Wide<'a, Category> => "Selected categories.",
    }
}

fields! {
    /// Broadcast service change.
    #[derive(Debug)]
    Broadcast<'a> {
        required { 0x01 mode: u8 => "Messaging mode." }
        optional {
            0x10 state: BroadcastState<'a> => "GSM or WCDMA channels.",
            0x11 cdma: CdmaState<'a> => "CDMA service categories.",
        }
    }
}

fields! {
    /// New service center.
    ChangeCenter<'a> {
        required { 0x01 digits: &'a [u8] => "Address." }
        optional { 0x10 kind: &'a [u8] => "Address type characters." }
    }
}

fields! {
    /// Message store.
    #[derive(Debug)]
    Storage {
        required { 0x01 storage: u8 => "Storage type." }
        optional { 0x10 mode: u8 => "Messaging mode." }
    }
}

fields! {
    /// Message store capacity.
    #[derive(Debug)]
    Capacity {
        required { 0x01 max: u32 => "Maximum message count." }
        optional { 0x10 free: u32 => "Available slots." }
    }
}

fields! {
    /// Client memory availability.
    #[derive(Debug)]
    Availability {
        required { 0x01 available: bool => "Space available for messages." }
        optional {}
    }
}

fields! {
    /// Reported client memory availability.
    #[derive(Debug, Default)]
    Memory {
        required {}
        optional { 0x10 available: bool => "Memory available." }
    }
}

structure! {
    /// Message storage and radio family.
    #[derive(Debug, PartialEq, Eq)]
    Store {
        storage: u8 => "Storage type.",
        mode: u8 => "Messaging mode.",
    }
}

fields! {
    /// Storage exhaustion.
    #[derive(Debug)]
    Full {
        required { 0x01 store: Store => "Full store." }
        optional {}
    }
}

fields! {
    /// Domain selection.
    #[derive(Debug)]
    Preference {
        required { 0x01 domain: u8 => "Preferred domain." }
        optional {}
    }
}

fields! {
    /// Per-network domain selection.
    #[derive(Debug, Default)]
    Domains {
        required {}
        optional {
            0x10 lte: u8 => "LTE preference.",
            0x11 legacy: u8 => "GSM and WCDMA preference.",
        }
    }
}

fields! {
    /// Per-network domain update outcome.
    #[derive(Debug, Default)]
    DomainResult {
        required {}
        optional {
            0x10 lte: u16 => "LTE outcome.",
            0x11 legacy: u16 => "GSM and WCDMA outcome.",
        }
    }
}

structure! {
    /// One waiting message category.
    #[derive(Debug, PartialEq, Eq)]
    Count {
        kind: u8 => "Message category.",
        active: bool => "Active indication.",
        count: u8 => "Waiting messages.",
    }
}

fields! {
    /// Message waiting summary.
    #[derive(Debug)]
    Waiting<'a> {
        required { 0x01 counts: Sequence<'a, Count> => "Waiting message categories." }
        optional {}
    }
}

fields! {
    /// Preferred messaging client.
    #[derive(Debug)]
    Selection {
        required { 0x01 primary: bool => "Select the client as primary." }
        optional {}
    }
}

fields! {
    /// Primary client status.
    #[derive(Debug, Default)]
    Primary {
        required {}
        optional { 0x10 primary: bool => "Client selected as primary." }
    }
}

structure! {
    /// SMS transport.
    #[derive(Debug, PartialEq, Eq)]
    Bearer {
        kind: u8 => "Transport type.",
        capability: u8 => "Message family.",
    }
}

fields! {
    /// SMS transport layer state.
    #[derive(Debug, Default)]
    Layer {
        required {}
        optional {
            0x10 registered: bool => "Registered on transport.",
            0x11 bearer: Bearer => "Current transport type.",
        }
    }
}

fields! {
    /// SMS transport change.
    #[derive(Debug)]
    TransportEvent {
        required { 0x01 registered: bool => "Registered on transport." }
        optional { 0x10 bearer: Bearer => "Current transport type." }
    }
}

fields! {
    /// Messaging service binding.
    #[derive(Debug)]
    Subscription {
        required { 0x01 subscription: u8 => "Subscription index." }
        optional {}
    }
}

fields! {
    /// Reported subscription.
    #[derive(Debug, Default)]
    Binding {
        required {}
        optional { 0x10 subscription: u8 => "Subscription index." }
    }
}

fields! {
    /// Default parameters for outgoing messages.
    #[derive(Default)]
    Parameters<'a> {
        required {}
        optional {
            0x10 destination: Short<'a> => "Destination address.",
            0x11 protocol: u8 => "Protocol identifier.",
            0x12 coding: u8 => "Data coding scheme.",
            0x13 validity: u8 => "Validity interval.",
        }
    }
}

fields! {
    /// Set defaults for a radio family.
    #[derive(Default)]
    Update<'a> {
        required { 0x01 mode: u8 => "Messaging mode." }
        optional {
            0x10 destination: Short<'a> => "Destination address.",
            0x11 protocol: u8 => "Protocol identifier.",
            0x12 coding: u8 => "Data coding scheme.",
            0x13 validity: u8 => "Validity interval.",
        }
    }
}

fields! {
    /// SMS call status.
    #[derive(Debug)]
    Call {
        required { 0x01 status: u8 => "Call status." }
        optional {}
    }
}

fields! {
    /// Deferred PDU submission.
    Submission<'a> {
        required { 0x01 pdu: Pdu<'a> => "Outgoing message." }
        optional {
            0x10 dedicated: Dedicated => "Dedicated channel preferences.",
            0x11 follow: bool => "Retain dedicated channel.",
            0x12 timer: u8 => "Link timer in seconds.",
            0x13 ims: bool => "Use IMS.",
            0x14 retry: bool => "Retry indicator.",
            0x15 previous: u32 => "Original message identifier.",
            0x16 token: u32 => "Correlation token.",
            0x17 link: bool => "Force link control.",
        }
    }
}

fields! {
    /// Deferred delivery acknowledgement.
    #[derive(Debug)]
    Acknowledgement {
        required { 0x01 receipt: Receipt => "Delivery identity and disposition." }
        optional {
            0x10 cdma: CdmaError => "CDMA error.",
            0x11 gsm: GsmError => "GSM or WCDMA error.",
            0x12 ims: bool => "Acknowledge over IMS.",
            0x13 token: u32 => "Correlation token.",
        }
    }
}

fields! {
    /// Deferred transmission from storage.
    #[derive(Debug)]
    Saved {
        required { 0x01 source: Source => "Stored message." }
        optional {
            0x10 ims: bool => "Use IMS.",
            0x11 token: u32 => "Correlation token.",
        }
    }
}

fields! {
    /// Deferred message submission result.
    #[derive(Default)]
    Outcome<'a> {
        required { 0x01 result: u16 => "QMI error code." }
        optional {
            0x10 id: u16 => "Message reference.",
            0x11 cdma: u16 => "CDMA cause.",
            0x12 class: u8 => "CDMA error class.",
            0x13 gsm: Cause => "GSM or WCDMA failure cause.",
            0x14 failure: u8 => "Delivery failure type.",
            0x15 cause: u8 => "Delivery failure cause.",
            0x16 alpha: Short<'a> => "Call control alpha identifier.",
            0x17 token: u32 => "Correlation token.",
        }
    }
}

fields! {
    /// Deferred acknowledgement result.
    #[derive(Debug)]
    ReceiptStatus {
        required { 0x01 result: u16 => "QMI error code." }
        optional {
            0x10 failure: u8 => "Failure cause.",
            0x11 token: u32 => "Correlation token.",
        }
    }
}

fields! {
    /// Message service status.
    #[derive(Debug, Default)]
    Readiness {
        required {}
        optional {
            0x10 reported: bool => "Changes subscribed.",
            0x11 ready: u32 => "SMS readiness mask.",
        }
    }
}

fields! {
    /// Message service status change.
    #[derive(Debug)]
    Status {
        required { 0x01 ready: u32 => "SMS readiness mask." }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Read the SMS center.
    GetCenter 0x0034 (Empty => Center<'a>)
    /// Set the SMS center.
    SetCenter 0x0035 (ChangeCenter<'a> => Empty)
    /// Read maximum and available message counts.
    GetCapacity 0x0036 (Storage => Capacity)
    /// Report space for incoming messages.
    SetMemory 0x003b (Availability => Empty)
    /// Read domain preference.
    GetDomain 0x0040 (Empty => Preference)
    /// Set domain preference.
    SetDomain 0x0041 (Preference => Empty)
    /// Read message waiting counts.
    GetWaiting 0x0043 (Empty => Waiting<'a>)
    /// Select the primary messaging client.
    SetPrimary 0x0045 (Selection => Empty)
    /// Query SMS transport.
    GetLayer 0x0048 (Empty => Layer)
    /// Bind the client to a subscription.
    Bind 0x004c (Subscription => Empty)
    /// Read notification mask.
    GetEvents 0x004d (Empty => Registration)
    /// Query default SMS parameters.
    GetParameters 0x004e (Mode => Parameters<'a>)
    /// Update default parameters.
    SetParameters 0x004f (Update<'a> => Empty)
    /// Read per-network domain preferences.
    GetDomains 0x0051 (Empty => Domains)
    /// Set per-network domain preferences.
    SetDomains 0x0052 (Domains => DomainResult)
    /// Read client memory status.
    GetMemory 0x0056 (Empty => Memory)
    /// Read primary messaging client status.
    GetPrimary 0x0057 (Empty => Primary)
    /// Query subscription.
    GetBinding 0x0058 (Empty => Binding)
    /// Submit a message with deferred result.
    Submit 0x0059 (Submission<'a> => Empty)
    /// Acknowledge delivery with deferred result.
    Acknowledge 0x005a (Acknowledgement => Empty)
    /// Transmit from storage with deferred result.
    SendStored 0x005b (Saved => Empty)
    /// Query SMS service readiness.
    GetReady 0x005c (Empty => Readiness)
    /// Update message waiting counts.
    SetWaiting 0x005f (Waiting<'a> => Empty)
}

notices! { SERVICE, 'a;
    /// Storage exhausted.
    MemoryFull 0x003f (Full)
    /// Message waiting indicator.
    WaitingChanged 0x0044 (Waiting<'a>)
    /// Transport information.
    LayerChanged 0x0049 (TransportEvent)
    /// SMS call status.
    CallChanged 0x0050 (Call)
    /// Submission result.
    Submitted 0x0059 (Outcome<'a>)
    /// Acknowledgement result.
    Acknowledged 0x005a (ReceiptStatus)
    /// Stored submission result.
    StoredSent 0x005b (Outcome<'a>)
    /// SMS service readiness.
    Ready 0x005d (Status)
    /// Cell broadcast configuration.
    ChannelsChanged 0x005e (Broadcast<'a>)
}
