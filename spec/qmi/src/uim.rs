//! User identity module (UIM). The modem owns card transport. Slot
//! numbers are one-based on the wire. Card status indices are zero-based.
//! Credentials, card identifiers, files and APDUs are opaque byte strings.
//!
//! Protocol reference: libqmi data/qmi-service-uim.json.
use crate::radio::{Empty, Short, Supported, fields, methods, notices, structure};
pub mod card;
pub mod channel;
pub mod extended;
pub mod file;
pub mod pin;

/// QRTR user identity module service.
pub const SERVICE: u32 = 0x0b;
/// Report card insertion, removal and application state.
pub const CARD_EVENTS: u32 = 1;
/// Report physical to logical slot mapping events.
pub const SLOT_EVENTS: u32 = 1 << 4;
structure! {
    /// UIM session selector.
    #[derive(PartialEq, Eq)]
    Session<'a> {
        kind: u8 => "Provisioning, non-provisioning or slot session.",
        aid: Short<'a> => "Application identifier when needed.",
    }
}

structure! {
    /// Card command status words.
    #[derive(Debug, PartialEq, Eq)]
    Status {
        sw1: u8 => "First status byte.",
        sw2: u8 => "Second status byte.",
    }
}

impl Status {
    /// Combine SW1 and SW2 in card protocol order.
    pub const fn value(self) -> u16 {
        u16::from_be_bytes([self.sw1, self.sw2])
    }
}
fields! {
    /// Event subscriptions.
    #[derive(Debug, PartialEq, Eq)]
    Registration {
        required { 0x01 mask: u32 => "Requested event groups." }
        optional {}
    }
}

fields! {
    /// Accepted event groups.
    #[derive(Debug, Default)]
    Registered {
        required {}
        optional { 0x10 mask: u32 => "Registered event mask." }
    }
}

fields! {
    /// SIM power selector.
    #[derive(Debug, PartialEq, Eq)]
    Slot {
        required { 0x01 slot: u8 => "Logical card slot." }
        optional {}
    }
}

fields! {
    /// Physical slot selection.
    #[derive(Debug, PartialEq, Eq)]
    Switch {
        required {
            0x01 logical: u8 => "Destination logical slot.",
            0x02 physical: u32 => "Physical slot to connect.",
        }
        optional {}
    }
}

structure! {
    /// Provisioning request.
    #[derive(Debug)]
    Provision {
        kind: u8 => "Session type.",
        active: bool => "Activate the selected application.",
    }
}

structure! {
    /// Application selector.
    #[derive(PartialEq, Eq)]
    Application<'a> {
        slot: u8 => "Logical slot.",
        aid: Short<'a> => "Application identifier.",
    }
}

fields! {
    /// Change a provisioning session.
    Provisioning<'a> {
        required { 0x01 choice: Provision => "Requested session state." }
        optional { 0x10 app: Application<'a> => "Selected card application." }
    }
}

fields! {
    /// Request the display name of a card application.
    LabelQuery<'a> {
        required { 0x01 app: Application<'a> => "Application to query." }
        optional {}
    }
}

fields! {
    /// Application label.
    #[derive(Default)]
    Label<'a> {
        required {}
        optional { 0x10 name: Short<'a> => "Application label bytes." }
    }
}

fields! {
    /// Subscription confirmation.
    Approval<'a> {
        required {
            0x01 session: Session<'a> => "Session to confirm.",
            0x02 approved: bool => "Subscription permitted.",
            0x03 encrypted: Short<'a> => "Encrypted subscriber identity.",
        }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Reset this UIM service client.
    Reset 0x0000 (Empty => Empty)
    /// Discover supported commands.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Read a transparent file.
    ReadFile 0x0020 (file::Read<'a> => file::Content<'a>)
    /// Read one or more records.
    ReadRecord 0x0021 (file::ReadRecords<'a> => file::Records<'a>)
    /// Update a transparent file.
    WriteFile 0x0022 (file::Write<'a> => file::Written)
    /// Update one record.
    WriteRecord 0x0023 (file::Write<'a> => file::Written)
    /// Read card file attributes.
    GetAttributes 0x0024 (file::Query<'a> => file::Info<'a>)
    /// Enable or disable PIN protection.
    SetProtection 0x0025 (pin::Protect<'a> => pin::Result)
    /// Submit a caller-provided PIN.
    VerifyPin 0x0026 (pin::Verify<'a> => pin::Result)
    /// Set a replacement PIN with a supplied PUK.
    UnblockPin 0x0027 (pin::Replace<'a> => pin::Result)
    /// Replace a PIN using its current value.
    ChangePin 0x0028 (pin::Replace<'a> => pin::Result)
    /// Register a refresh file set.
    WatchRefresh 0x002a (file::Watch<'a> => Empty)
    /// Report completion of a card refresh.
    CompleteRefresh 0x002c (file::Complete<'a> => Empty)
    /// Subscribe to card and slot events.
    Register 0x002e (Registration => Registered)
    /// Query cards and applications.
    GetCards 0x002f (Empty => card::Status<'a>)
    /// Power down one SIM.
    PowerOff 0x0030 (Slot => Empty)
    /// Power up one SIM.
    PowerOn 0x0031 (Slot => Empty)
    /// Change provisioning session activation.
    ProvisionSession 0x0038 (Provisioning<'a> => Empty)
    /// Query application label.
    GetLabel 0x0039 (LabelQuery<'a> => Label<'a>)
    /// Read selection and personalization settings.
    GetConfig 0x003a (card::Query => card::Configuration<'a>)
    /// Exchange one card APDU.
    SendApdu 0x003b (channel::Transfer<'a> => channel::Response<'a>)
    /// Open or close a card channel.
    LogicalChannel 0x003f (channel::Change<'a> => channel::Opened<'a>)
    /// Report subscription approval.
    Confirm 0x0040 (Approval<'a> => Empty)
    /// Open a logical channel.
    OpenChannel 0x0042 (channel::Open<'a> => channel::Opened<'a>)
    /// Subscribe to all refresh events on a session.
    WatchAll 0x0044 (file::All<'a> => Empty)
    /// Associate a physical slot with a logical slot.
    SwitchSlot 0x0046 (Switch => Empty)
    /// Read physical slot status.
    GetSlots 0x0047 (Empty => card::Slots<'a>)
}

notices! { SERVICE, 'a;
    /// Card application status update.
    CardChanged 0x0032 (card::Status<'a>)
    /// Card refresh event.
    Refresh 0x0033 (file::Refresh<'a>)
    /// Physical slot update.
    SlotChanged 0x0048 (card::Slots<'a>)
}
