//! Phonebook record operations, readiness and service-number changes.
//! Wire reference: GobiConnectionMgmtAPIStructs.h, byte-length PBM profile.
use super::{Directory, Phonebook, Query, SERVICE};
use crate::{
    ServiceError, ServiceResult,
    packed::{Element, Reader, Sequence, Writer},
    radio::{Empty, Short, Wide, fields, methods, notices, structure},
};
/// Record change events.
pub const CHANGES: u32 = 1;
/// Phonebook readiness.
pub const READY: u32 = 2;
/// Emergency directory changes.
pub const EMERGENCY: u32 = 4;
/// Additional number labels.
pub const LABELS: u32 = 16;
/// Group names.
pub const GROUPS: u32 = 32;
/// Refresh in progress.
pub const REFRESH_START: u8 = 1;
/// Refresh completed.
pub const REFRESH_END: u8 = 2;
/// Text expressed in little-endian UCS-2 code units.
/// The one-byte length counts bytes.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Name<'a>(&'a [u8]);
impl<'a> Name<'a> {
    /// Check byte parity and representable length.
    pub fn new(bytes: &'a [u8]) -> Option<Self> {
        (bytes.len() < 256 && bytes.len().is_multiple_of(2)).then_some(Self(bytes))
    }
    /// Iterate over code units without interpreting characters.
    pub fn units(self) -> impl ExactSizeIterator<Item = u16> + 'a {
        self.0
            .as_chunks::<2>()
            .0
            .iter()
            .copied()
            .map(u16::from_le_bytes)
    }
    /// Borrow the original encoded bytes.
    pub const fn bytes(self) -> &'a [u8] {
        self.0
    }
}
impl<'a> Element<'a> for Name<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Self::new(r.octets(255)?).ok_or(ServiceError::Value(r.tag()))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.octets(self.0, 255)
    }
}
structure! {
    /// Inclusive record interval.
    #[derive(Debug, PartialEq, Eq)]
    Span {
        phonebook: Phonebook => "Target phonebook.",
        first: u16 => "Starting index.",
        last: u16 => "Ending index.",
    }
}

fields! {
    /// Select records.
    #[derive(Debug)]
    Range {
        required { 0x01 span: Span => "Inclusive record interval." }
        optional {}
    }
}

fields! {
    /// Record transfer acceptance.
    #[derive(Debug, Default)]
    Count {
        required {}
        optional { 0x10 count: u16 => "Number of records to follow." }
    }
}

structure! {
    /// One stored address.
    Address<'a> {
        kind: u8 => "Number type.",
        plan: u8 => "Numbering plan.",
        digits: Short<'a> => "Address bytes.",
    }
}

structure! {
    /// Basic phonebook record.
    Record<'a> {
        id: u16 => "Record identifier.",
        number: Address<'a> => "Primary number.",
        name: Name<'a> => "Primary name.",
    }
}

structure! {
    /// Ordered record delivery.
    Batch<'a> {
        sequence: u16 => "Packet sequence.",
        phonebook: Phonebook => "Source phonebook.",
        records: Sequence<'a, Record<'a>> => "Basic records.",
    }
}

structure! {
    /// Secondary name by record ID.
    Alias<'a> {
        id: u16 => "Record identifier.",
        name: Name<'a> => "Second name.",
    }
}

structure! {
    /// Extra number and label reference.
    Additional<'a> {
        number: Address<'a> => "Additional number.",
        tag: u8 => "Label identifier.",
    }
}

structure! {
    /// Additional numbers by record ID.
    Numbers<'a> {
        id: u16 => "Record identifier.",
        entries: Sequence<'a, Additional<'a>> => "Numbers and labels.",
    }
}

structure! {
    /// Group memberships by record ID.
    Groups<'a> {
        id: u16 => "Record identifier.",
        groups: Short<'a> => "Group identifiers.",
    }
}

structure! {
    /// Email addresses by record ID.
    Emails<'a> {
        id: u16 => "Record identifier.",
        addresses: Sequence<'a, Name<'a>> => "Email addresses.",
    }
}

structure! {
    /// Record visibility.
    #[derive(Debug)]
    Visibility {
        id: u16 => "Record identifier.",
        hidden: bool => "Hidden attribute.",
    }
}

fields! {
    /// Result packet from a record read.
    Rows<'a> {
        required { 0x01 batch: Batch<'a> => "Packet sequence and records." }
        optional {
            0x10 names: Sequence<'a, Alias<'a>> => "Secondary names.",
            0x11 numbers: Sequence<'a, Numbers<'a>> => "Additional numbers.",
            0x12 groups: Sequence<'a, Groups<'a>> => "Group memberships.",
            0x13 emails: Sequence<'a, Emails<'a>> => "Email addresses.",
            0x14 visibility: Sequence<'a, Visibility> => "Record attributes.",
        }
    }
}

structure! {
    /// Stored record.
    Entry<'a> {
        phonebook: Phonebook => "Target phonebook.",
        record: Record<'a> => "Basic record.",
    }
}

fields! {
    /// Create or replace one record.
    Write<'a> {
        required { 0x01 entry: Entry<'a> => "Record content." }
        optional {
            0x10 second: Name<'a> => "Second name.",
            0x11 numbers: Sequence<'a, Additional<'a>> => "Additional numbers.",
            0x12 groups: Short<'a> => "Group identifiers.",
            0x13 emails: Sequence<'a, Name<'a>> => "Email addresses.",
        }
    }
}

structure! {
    /// Select one record.
    #[derive(Debug, PartialEq, Eq)]
    Key {
        phonebook: Phonebook => "Target phonebook.",
        id: u16 => "Record identifier.",
    }
}

fields! {
    /// Record selector.
    #[derive(Debug)]
    Selection {
        required { 0x01 key: Key => "Record key." }
        optional {}
    }
}

fields! {
    /// Modem-assigned record identifier.
    #[derive(Debug, Default)]
    Identifier {
        required {}
        optional { 0x10 id: u16 => "Record identifier." }
    }
}

fields! {
    /// Record query.
    Search<'a> {
        required { 0x01 phonebook: Phonebook => "Target phonebook." }
        optional {
            0x10 number: Short<'a> => "Number bytes.",
            0x11 name: Name<'a> => "Name.",
        }
    }
}

fields! {
    /// Search results.
    #[derive(Debug, Default)]
    Matches<'a> {
        required {}
        optional { 0x10 ids: Wide<'a, u16> => "Matching records." }
    }
}

structure! {
    /// One record changed.
    #[derive(Debug)]
    Change {
        phonebook: Phonebook => "Source phonebook.",
        operation: u8 => "Add, modify or delete.",
        id: u16 => "Record identifier.",
    }
}

fields! {
    /// Record update indication.
    #[derive(Debug)]
    Update {
        required { 0x01 change: Change => "Modified record." }
        optional {}
    }
}

structure! {
    /// Phonebook status.
    #[derive(Debug, PartialEq, Eq)]
    Status {
        phonebook: Phonebook => "Source phonebook.",
        value: u8 => "State code.",
    }
}

fields! {
    /// Current phonebook state.
    #[derive(Debug, Default)]
    State {
        required {}
        optional { 0x10 status: Status => "Readiness or restriction." }
    }
}

fields! {
    /// Phonebook refresh indication.
    #[derive(Debug)]
    Refreshing {
        required { 0x01 status: Status => "Refresh start or end." }
        optional {}
    }
}

fields! {
    /// Ready phonebook masks per session.
    #[derive(Debug)]
    Available<'a> {
        required { 0x01 sessions: Sequence<'a, Phonebook> => "Session and bit mask." }
        optional {}
    }
}

fields! {
    /// Updated service numbers.
    Emergency<'a> {
        required { 0x01 fixed: Sequence<'a, Short<'a>> => "Device entries." }
        optional {
            0x10 saved: Sequence<'a, Short<'a>> => "Nonvolatile entries.",
            0x11 cards: Sequence<'a, Directory<'a>> => "Card entries.",
            0x12 networks: Sequence<'a, Directory<'a>> => "Network entries.",
            0x13 extra_fixed: Sequence<'a, Short<'a>> => "Additional device entries.",
            0x14 extra_saved: Sequence<'a, Short<'a>> => "Additional nonvolatile entries.",
        }
    }
}

structure! {
    /// Named group or additional number label.
    Label<'a> {
        id: u8 => "Identifier.",
        name: Name<'a> => "Name.",
    }
}

structure! {
    /// Labels in one session.
    Catalog<'a> {
        session: u8 => "Card session.",
        labels: Sequence<'a, Label<'a>> => "Identifiers and names.",
    }
}

fields! {
    /// Label query results.
    #[derive(Default)]
    Catalogs<'a> {
        required {}
        optional { 0x10 sessions: Sequence<'a, Catalog<'a>> => "Session catalogs." }
    }
}

structure! {
    /// One label edit.
    Edit<'a> {
        session: u8 => "Card session.",
        operation: u8 => "Change type.",
        label: Label<'a> => "Identifier and name.",
    }
}

fields! {
    /// Edit one group.
    ChangeGroup<'a> {
        required { 0x01 edit: Edit<'a> => "Requested change." }
        optional {}
    }
}

fields! {
    /// Edit one number label.
    #[derive(Default)]
    ChangeLabel<'a> {
        required {}
        optional { 0x10 edit: Edit<'a> => "Requested change." }
    }
}

structure! {
    /// Label selection.
    #[derive(Debug)]
    LabelId {
        session: u8 => "Card session.",
        id: u8 => "Assigned identifier.",
    }
}

fields! {
    /// Result of label update.
    #[derive(Debug, Default)]
    Edited {
        required {}
        optional { 0x10 label: LabelId => "Assigned identifier." }
    }
}

fields! {
    /// Label or group update.
    LabelEvent<'a> {
        required { 0x01 edit: Edit<'a> => "Reported change." }
        optional { 0x10 extended: Name<'a> => "Extended label." }
    }
}

fields! {
    /// Active phonebook subscription.
    #[derive(Debug, Default)]
    Subscription {
        required {}
        optional { 0x10 subscription: u8 => "Subscription index." }
    }
}

fields! {
    /// Card initialization completed.
    #[derive(Debug)]
    Initialized {
        required { 0x01 slot: u32 => "Physical slot number." }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Request phonebook records.
    Read 0x0004 (Range => Count)
    /// Write one record.
    WriteRecord 0x0005 (Write<'a> => Identifier)
    /// Delete one record.
    Delete 0x0006 (Selection => Identifier)
    /// Query matching records.
    Find 0x0008 (Search<'a> => Matches<'a>)
    /// List group names across sessions.
    GetGroups 0x000f (Empty => Catalogs<'a>)
    /// Edit a group.
    SetGroup 0x0010 (ChangeGroup<'a> => Edited)
    /// Inspect phonebook readiness.
    GetState 0x0011 (Query => State)
    /// Find the next free record.
    NextFree 0x0014 (Selection => Identifier)
    /// Locate the next occupied record.
    Next 0x0015 (Selection => Identifier)
    /// Read additional number labels.
    GetLabels 0x0016 (Empty => Catalogs<'a>)
    /// Edit one number label.
    SetLabel 0x0017 (ChangeLabel<'a> => Edited)
    /// Select a subscription.
    Bind 0x001a (Subscription => Empty)
    /// Query the active subscription.
    GetSubscription 0x001b (Empty => Subscription)
}

notices! { SERVICE, 'a;
    /// Record batch.
    Records 0x0004 (Rows<'a>)
    /// Record update.
    Changed 0x0009 (Update)
    /// Refresh start or end.
    Refresh 0x000a (Refreshing)
    /// Phonebook ready.
    Ready 0x000b (Query)
    /// Service directory update.
    EmergencyChanged 0x000c (Emergency<'a>)
    /// Available books by session.
    AllReady 0x000d (Available<'a>)
    /// Additional number label update.
    LabelChanged 0x0018 (LabelEvent<'a>)
    /// Group update.
    GroupChanged 0x0019 (LabelEvent<'a>)
    /// Card initialization completed.
    SimReady 0x0021 (Initialized)
}
