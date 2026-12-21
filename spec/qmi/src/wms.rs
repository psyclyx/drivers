//! Wireless messaging service (WMS). The owner supplies a complete
//! encoded PDU. The modem controls message references and storage.
//!
//! Protocol reference: libqmi data/qmi-service-wms.json.
use crate::{
    Error, ServiceResult,
    packed::{Element, Reader, Sequence, Writer},
    radio::{Empty, Long, Short, Supported, Wide, fields, methods, notices, structure},
};
pub mod extended;
/// QRTR wireless messaging service.
pub const SERVICE: u32 = 5;
/// CDMA message format.
pub const CDMA: u8 = 0;
/// GSM and WCDMA point-to-point message format.
pub const POINT_TO_POINT: u8 = 6;
/// GSM and WCDMA broadcast message format.
pub const BROADCAST: u8 = 7;
/// Message waiting indicator format.
pub const WAITING: u8 = 8;
/// Mobile-terminated delivery requiring client acknowledgement.
pub const ACK: u8 = 0;
/// Delivery with no client acknowledgement.
pub const NO_ACK: u8 = 1;

fields! {
    /// Incoming message reporting.
    #[derive(Debug, Default)]
    Reports {
        required {}
        optional {
            0x10 enabled: bool => "Mobile-terminated delivery.",
            0x11 control: bool => "Mobile-originated control information.",
            0x12 waiting: bool => "Message waiting indicator.",
        }
    }
}

structure! {
    /// Stored message address.
    #[derive(Debug, PartialEq, Eq)]
    Location {
        storage: u8 => "Storage type.",
        index: u32 => "Stored message index.",
    }
}

structure! {
    /// Message content.
    Pdu<'a> {
        format: u8 => "Radio message format.",
        data: Long<'a> => "Encoded message bytes.",
    }
}

structure! {
    /// Direct incoming delivery.
    Transfer<'a> {
        ack: u8 => "Acknowledgement indicator.",
        transaction: u32 => "Message delivery transaction.",
        pdu: Pdu<'a> => "Transferred message.",
    }
}

structure! {
    /// Earthquake and tsunami warning.
    Warning<'a> {
        kind: u8 => "Notification type.",
        data: Long<'a> => "Notification bytes.",
    }
}

structure! {
    /// Warning network identification.
    #[derive(Debug)]
    Network {
        mcc: u16 => "Country code.",
        mnc: u16 => "Network code.",
    }
}

fields! {
    /// Incoming message event.
    #[derive(Default)]
    Delivery<'a> {
        required {}
        optional {
            0x10 stored: Location => "Message stored by the modem.",
            0x11 transfer: Transfer<'a> => "Directly delivered message.",
            0x12 mode: u8 => "Radio messaging mode.",
            0x13 warning: Warning<'a> => "Warning notification.",
            0x14 network: Network => "Warning source.",
            0x15 smsc: &'a [u8] => "Message center address.",
            0x16 ims: bool => "Delivered over IMS.",
            0x17 control: extended::Control<'a> => "Outgoing call control information.",
        }
    }
}

structure! {
    /// CDMA dedicated channel preferences.
    #[derive(Debug)]
    Dedicated {
        force: bool => "Force a dedicated channel.",
        option: u8 => "Service option.",
    }
}

fields! {
    /// Outgoing PDU request.
    Send<'a> {
        required { 0x01 pdu: Pdu<'a> => "Message to submit." }
        optional {
            0x10 dedicated: Dedicated => "CDMA channel selection.",
            0x11 follow: bool => "Continue using the dedicated channel.",
            0x12 timer: u8 => "GSM or WCDMA link timer.",
            0x13 ims: bool => "Request IMS transport.",
        }
    }
}

fields! {
    /// Outgoing message reference.
    #[derive(Debug, PartialEq, Eq)]
    Submitted {
        required { 0x01 id: u16 => "Reference assigned by the modem." }
        optional {}
    }
}

structure! {
    /// 3GPP messaging error.
    #[derive(Debug, PartialEq, Eq)]
    Cause {
        relay: u16 => "Relay protocol cause.",
        transport: u8 => "Transfer protocol cause.",
    }
}

fields! {
    /// Additional raw send refusal fields.
    #[derive(Debug, Default)]
    Failure {
        required {}
        optional {
            0x10 cdma: u16 => "CDMA cause.",
            0x11 class: u8 => "CDMA error class.",
            0x12 gsm: Cause => "GSM or WCDMA failure cause.",
            0x13 failure: u8 => "Delivery failure type.",
        }
    }
}

structure! {
    /// PDU storage request.
    Stored<'a> {
        storage: u8 => "Target storage.",
        pdu: Pdu<'a> => "Encoded message.",
    }
}

fields! {
    /// Write one message.
    Save<'a> {
        required { 0x01 message: Stored<'a> => "Stored PDU and destination." }
        optional {}
    }
}

fields! {
    /// Storage write result.
    #[derive(Debug, PartialEq, Eq)]
    Saved {
        required { 0x01 index: u32 => "Assigned index." }
        optional {}
    }
}

fields! {
    /// Stored message query.
    #[derive(Debug)]
    Read {
        required { 0x01 location: Location => "Message address." }
        optional {
            0x10 mode: u8 => "Radio messaging mode.",
            0x11 ims: bool => "IMS message.",
        }
    }
}

structure! {
    /// Stored PDU.
    Tagged<'a> {
        tag: u8 => "Read, unread or outgoing tag.",
        pdu: Pdu<'a> => "Message content.",
    }
}

fields! {
    /// Stored message contents.
    Content<'a> {
        required { 0x01 message: Tagged<'a> => "Stored PDU with tag." }
        optional {}
    }
}

structure! {
    /// Stored message tag update.
    #[derive(Debug)]
    Change {
        location: Location => "Stored message address.",
        tag: u8 => "Replacement tag.",
    }
}

fields! {
    /// Change a message tag.
    #[derive(Debug)]
    Tag {
        required { 0x01 change: Change => "Target and replacement." }
        optional { 0x10 mode: u8 => "Messaging mode." }
    }
}

fields! {
    /// Stored message selection for deletion.
    #[derive(Debug)]
    Removal {
        required { 0x01 storage: u8 => "Storage type." }
        optional {
            0x10 index: u32 => "One stored message index.",
            0x11 tag: u8 => "Tag filter.",
            0x12 mode: u8 => "Radio messaging mode.",
        }
    }
}

fields! {
    /// Active message protocol.
    #[derive(Debug, PartialEq, Eq)]
    Protocol {
        required { 0x01 protocol: u8 => "Protocol code." }
        optional {}
    }
}

fields! {
    /// Stored message list selector.
    #[derive(Debug)]
    Filter {
        required { 0x01 storage: u8 => "Storage type." }
        optional {
            0x11 tag: u8 => "Tag filter.",
            0x12 mode: u8 => "Radio messaging mode.",
        }
    }
}

structure! {
    /// Stored message list entry.
    #[derive(Debug, PartialEq, Eq)]
    Entry {
        index: u32 => "Stored message index.",
        tag: u8 => "Current message tag.",
    }
}

/// The WMS list command prefixes its array with a 32-bit count.
/// Reject impossible counts against the enclosing TLV before iterating.
#[derive(Clone, Copy, Debug)]
pub struct Entries<'a>(pub Sequence<'a, Entry>);
impl<'a> Element<'a> for Entries<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        let n = usize::try_from(r.u32()?).map_err(|_| Error::Length)?;
        Ok(Self(Sequence::take_entries(r, n)?))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.u32(u32::try_from(self.0.len()).map_err(|_| Error::Length)?)?;
        self.0.put_entries(w)
    }
}
fields! {
    /// Stored message list.
    #[derive(Debug)]
    List<'a> {
        required { 0x01 entries: Entries<'a> => "Message indices and tags." }
        optional {}
    }
}

structure! {
    /// Incoming message route.
    #[derive(Debug, PartialEq, Eq)]
    Route {
        kind: u8 => "Message type.",
        class: u8 => "Message class.",
        storage: u8 => "Storage type.",
        action: u8 => "Receipt action.",
    }
}

fields! {
    /// Message routing table.
    #[derive(Debug)]
    Routes<'a> {
        required { 0x01 routes: Wide<'a, Route> => "Delivery rules." }
        optional { 0x10 reports: u8 => "Transfer status report policy." }
    }
}

structure! {
    /// Incoming transfer acknowledgement.
    #[derive(Debug, PartialEq, Eq)]
    Receipt {
        transaction: u32 => "Delivery transaction.",
        protocol: u8 => "Messaging protocol.",
        success: bool => "Delivery accepted.",
    }
}

structure! {
    /// Negative CDMA acknowledgement.
    #[derive(Debug)]
    CdmaError {
        class: u8 => "Error class.",
        cause: u8 => "Cause code.",
    }
}

structure! {
    /// Negative 3GPP acknowledgement.
    #[derive(Debug)]
    GsmError {
        relay: u8 => "Relay protocol cause.",
        transport: u8 => "Transfer protocol cause.",
    }
}

fields! {
    /// Delivery acknowledgement request.
    #[derive(Debug)]
    Ack {
        required { 0x01 receipt: Receipt => "Delivery identity and disposition." }
        optional {
            0x10 cdma: CdmaError => "CDMA error.",
            0x11 gsm: GsmError => "GSM or WCDMA error.",
            0x12 ims: bool => "Delivery over IMS.",
        }
    }
}

fields! {
    /// Delivery acknowledgement result.
    #[derive(Debug, Default)]
    Acknowledged {
        required {}
        optional { 0x10 failure: u8 => "Failure cause." }
    }
}

structure! {
    /// Cell broadcast setting.
    #[derive(Debug)]
    Activation {
        mode: u8 => "Messaging mode.",
        enabled: bool => "Enable cell broadcast.",
    }
}

fields! {
    /// Cell broadcast activation.
    #[derive(Debug)]
    Broadcast {
        required { 0x01 activation: Activation => "Broadcast mode." }
        optional { 0x10 unfiltered: bool => "Allow all broadcast channels." }
    }
}

structure! {
    /// Broadcast channel interval.
    #[derive(Debug, PartialEq, Eq)]
    Range {
        first: u16 => "Lowest channel.",
        last: u16 => "Highest channel.",
        selected: bool => "Select the interval.",
    }
}

fields! {
    /// Broadcast configuration.
    #[derive(Debug)]
    Channels<'a> {
        required { 0x01 mode: u8 => "Messaging mode." }
        optional { 0x10 channels: Wide<'a, Range> => "Broadcast intervals.",
            0x11 categories: Wide<'a, extended::Category> => "CDMA categories." }
    }
}

fields! {
    /// Messaging mode selector.
    #[derive(Debug, PartialEq, Eq)]
    Mode {
        required { 0x01 mode: u8 => "Radio messaging mode." }
        optional {}
    }
}

structure! {
    /// Broadcast configuration and activation.
    #[derive(Debug)]
    BroadcastState<'a> {
        enabled: bool => "Enabled state.",
        channels: Wide<'a, Range> => "Broadcast intervals.",
    }
}

fields! {
    /// Broadcast query result.
    #[derive(Debug, Default)]
    Current<'a> {
        required {}
        optional { 0x10 state: BroadcastState<'a> => "Active configuration.",
           0x11 cdma:extended::CdmaState<'a> => "CDMA configuration." }
    }
}

structure! {
    /// Stored message for transmission.
    #[derive(Debug)]
    Source {
        location: Location => "Stored message address.",
        mode: u8 => "Radio messaging mode.",
    }
}

fields! {
    /// Transmission from storage.
    #[derive(Debug)]
    Resend {
        required { 0x01 source: Source => "Message to submit." }
        optional { 0x10 ims: bool => "Use IMS transport." }
    }
}

fields! {
    /// Response to transmission from storage.
    #[derive(Debug, Default)]
    Result {
        required {}
        optional {
            0x10 id: u16 => "Message reference.",
            0x11 cdma: u16 => "CDMA cause.",
            0x12 class: u8 => "CDMA error class.",
            0x13 gsm: Cause => "GSM or WCDMA failure cause.",
            0x14 failure: u8 => "Delivery failure type.",
        }
    }
}

structure! {
    /// Service center address.
    Address<'a> {
        kind: [u8; 3] => "Address type characters.",
        digits: Short<'a> => "Address digits.",
    }
}

fields! {
    /// Service center update.
    Center<'a> {
        required { 0x01 address: Address<'a> => "New service center." }
        optional {}
    }
}

fields! {
    /// Transport registration subscription.
    #[derive(Debug, Default)]
    Registration {
        required {}
        optional {
            0x10 layer: bool => "Transport layer availability and capability.",
            0x11 transport: bool => "Network registration changes.",
            0x12 calls: bool => "Message call status.",
            0x13 ready: bool => "Service readiness.",
            0x14 channels: bool => "Broadcast subscription changes.",
        }
    }
}

fields! {
    /// Current transport network status.
    #[derive(Debug, Default)]
    Registered {
        required {}
        optional { 0x10 status: u8 => "Registration status code." }
    }
}

fields! {
    /// Transport status change.
    #[derive(Debug, PartialEq, Eq)]
    Transport {
        required { 0x01 status: u8 => "Registration status code." }
        optional {}
    }
}

methods! { SERVICE, 'a;
    /// Reset this messaging client.
    Reset 0x0000 (Empty => Empty)
    /// Select incoming message notifications.
    Configure 0x0001 (Reports => Empty)
    /// Query supported messages.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Submit an encoded PDU.
    Submit 0x0020 (Send<'a> => Submitted)
    /// Store one message.
    Write 0x0021 (Save<'a> => Saved)
    /// Read a stored PDU.
    ReadRaw 0x0022 (Read => Content<'a>)
    /// Change a stored message tag.
    SetTag 0x0023 (Tag => Empty)
    /// Remove selected messages.
    Delete 0x0024 (Removal => Empty)
    /// Query message protocol.
    GetProtocol 0x0030 (Empty => Protocol)
    /// List stored message references.
    ListMessages 0x0031 (Filter => List<'a>)
    /// Set incoming delivery rules.
    SetRoutes 0x0032 (Routes<'a> => Empty)
    /// Query incoming delivery rules.
    GetRoutes 0x0033 (Empty => Routes<'a>)
    /// Acknowledge a delivery.
    Acknowledge 0x0037 (Ack => Acknowledged)
    /// Enable or disable cell broadcast.
    Activate 0x003c (Broadcast => Empty)
    /// Configure cell broadcast channels.
    SetChannels 0x003d (Channels<'a> => Empty)
    /// Query cell broadcast configuration.
    GetChannels 0x003e (Mode => Current<'a>)
    /// Submit a stored message.
    SendStored 0x0042 (Resend => Result)
    /// Subscribe to network registration status.
    Register 0x0047 (Registration => Empty)
    /// Query transport registration.
    GetRegistration 0x004a (Empty => Registered)
}

notices! { SERVICE, 'a;
    /// Mobile-terminated delivery.
    Incoming 0x0001 (Delivery<'a>)
    /// Service center update.
    CenterChanged 0x0046 (Center<'a>)
    /// Transport registration update.
    RegistrationChanged 0x004b (Transport)
}
