//! Voice call control, supplementary services, USSD and DTMF.
//!
//! Protocol reference: libqmi data/qmi-service-voice.json.
//! Call identifiers belong to one service and can be recycled. The
//! authoritative call table arrives independently of command responses.
use crate::{
    packed::Sequence,
    radio::{Empty, Short, Supported, fields, methods, notices, structure},
};
pub mod extended;
/// QRTR voice service.
pub const SERVICE: u32 = 9;
/// Call state codes used by the service.
pub mod state {
    /// Outgoing call.
    pub const ORIGINATING: u8 = 1;
    /// Incoming call.
    pub const INCOMING: u8 = 2;
    /// In conversation.
    pub const ACTIVE: u8 = 3;
    /// Call control pending.
    pub const CONTROL: u8 = 4;
    /// Remote party alerting.
    pub const ALERTING: u8 = 5;
    /// Call on hold.
    pub const HELD: u8 = 6;
    /// Waiting incoming call.
    pub const WAITING: u8 = 7;
    /// Disconnect in progress.
    pub const DISCONNECTING: u8 = 8;
    /// Terminal state.
    pub const ENDED: u8 = 9;
    /// Call setup.
    pub const SETUP: u8 = 10;
    /// Pre-alerting.
    pub const PRE_ALERTING: u8 = 11;
}
/// USSD event requesting user input.
pub const ACTION_REQUIRED: u8 = 2;

fields! {
    /// Event subscriptions.
    #[derive(Debug, Default)]
    Indications {
        required {}
        optional {
            0x10 dtmf: bool => "DTMF.",
            0x11 privacy: bool => "Voice privacy.",
            0x12 supplementary: bool => "Supplementary service.",
            0x13 calls: bool => "Call state.",
            0x14 handover: bool => "Handover.",
            0x15 codec: bool => "Speech codec.",
            0x16 ussd: bool => "USSD.",
            0x18 modification: bool => "Call modification.",
            0x19 uus: bool => "User to user signaling.",
            0x1a charge: bool => "Advice of charge.",
            0x1b conference: bool => "Conference state.",
            0x1c burst: bool => "Extended international burst.",
            0x1d missed: bool => "Missed mobile-terminated page.",
        }
    }
}

fields! {
    /// Dial target.
    #[derive(Default)]
    Number<'a> {
        required { 0x01 digits: &'a [u8] => "Caller-supplied dial string." }
        optional {
            0x10 kind: u8 => "Call type.",
            0x11 clir: u8 => "Calling line identification restriction.",
            0x12 signaling: extended::Uus<'a> => "User-to-user signaling.",
            0x14 emergency: u8 => "Emergency service mask.",
            0x16 service: u32 => "Bearer service.",
            0x17 overflow: &'a [u8] => "Remaining bytes of a long SIP URI.",
            0x18 audio: u64 => "Audio direction flags.",
            0x19 video: u64 => "Video direction flags.",
            0x1a presentation: u32 => "Presentation indication.",
            0x1d participants: &'a [u8] => "Conference URI list.",
        }
    }
}

fields! {
    /// Call selection.
    #[derive(Debug, PartialEq, Eq)]
    Id {
        required { 0x01 id: u8 => "Call identifier." }
        optional {}
    }
}

fields! {
    /// Call command result.
    #[derive(Debug, Default)]
    Selected {
        required {}
        optional { 0x10 id: u8 => "Call identifier when supplied." }
    }
}

structure! {
    /// One call status.
    #[derive(Debug, PartialEq, Eq)]
    Call {
        id: u8 => "Call identifier.",
        state: u8 => "Call state code.",
        kind: u8 => "Service type.",
        direction: u8 => "One for outgoing and two for incoming.",
        mode: u8 => "Radio access mode.",
        multipart: u8 => "Multiparty indication.",
        line: u8 => "Alternate line selector.",
    }
}

structure! {
    /// Remote party address.
    Party<'a> {
        id: u8 => "Call identifier.",
        presentation: u8 => "Presentation indicator.",
        digits: Short<'a> => "Remote address bytes.",
    }
}

structure! {
    /// Alerting type.
    #[derive(Debug)]
    Alert {
        id: u8 => "Call identifier.",
        kind: u8 => "Alerting type.",
    }
}

fields! {
    /// Current call inventory.
    #[derive(Default)]
    Calls<'a> {
        required {}
        optional {
            0x10 calls: Sequence<'a, Call> => "Reported calls.",
            0x11 parties: Sequence<'a, Party<'a>> => "Remote numbers by call ID.",
            0x12 names: Sequence<'a, extended::Name<'a>> => "Caller names by call ID.",
            0x13 alerts: Sequence<'a, Alert> => "Alerting types.",
            0x18 reasons: Sequence<'a, extended::EndReason> => "Disconnection reasons.",
            0x1f audio: Sequence<'a, extended::Media> => "Audio directions.",
            0x20 video: Sequence<'a, extended::Media> => "Video directions.",
            0x22 uris: Sequence<'a, extended::Uri<'a>> => "SIP addresses.",
            0x23 continuity: Sequence<'a, extended::Continuity> => "Voice continuity after handover.",
        }
    }
}

fields! {
    /// Asynchronous call inventory.
    Update<'a> {
        required { 0x01 calls: Sequence<'a, Call> => "Reported calls." }
        optional {
            0x10 parties: Sequence<'a, Party<'a>> => "Remote numbers by call ID.",
            0x11 names: Sequence<'a, extended::Name<'a>> => "Caller names by call ID.",
            0x12 alerts: Sequence<'a, Alert> => "Alerting types.",
            0x14 reasons: Sequence<'a, extended::EndReason> => "Disconnection reasons.",
            0x1b audio: Sequence<'a, extended::Media> => "Audio directions.",
            0x1c video: Sequence<'a, extended::Media> => "Video directions.",
            0x1e uris: Sequence<'a, extended::Uri<'a>> => "SIP addresses.",
            0x1f continuity: Sequence<'a, extended::Continuity> => "Voice continuity after handover.",
            0x20 parents: Sequence<'a, extended::Parent> => "Previous calls after handover.",
        }
    }
}

impl<'a> Update<'a> {
    /// Construct an update without ancillary arrays.
    pub const fn new(calls: Sequence<'a, Call>) -> Self {
        Self {
            calls,
            parties: None,
            names: None,
            alerts: None,
            reasons: None,
            audio: None,
            video: None,
            uris: None,
            continuity: None,
            parents: None,
        }
    }
}

fields! {
    /// Call management request.
    #[derive(Debug)]
    Management {
        required {
            0x01 action: u8 => "Hold, release, transfer or conference operation.",
        }
        optional { 0x10 id: u8 => "Specific call when required." }
    }
}

structure! {
    /// Supplementary service event.
    #[derive(Debug)]
    Notification {
        id: u8 => "Related call.",
        kind: u8 => "Notification type.",
    }
}

fields! {
    /// Supplementary service indication.
    #[derive(Debug)]
    ServiceEvent {
        required { 0x01 notification: Notification => "Event and call." }
        optional {}
    }
}

structure! {
    /// Service selection.
    #[derive(Debug)]
    Change {
        action: u8 => "Requested operation.",
        reason: u8 => "Service reason.",
    }
}

fields! {
    /// Supplementary service update.
    ServiceRequest<'a> {
        required { 0x01 change: Change => "Service selector." }
        optional {
            0x10 classes: u8 => "Service classes.",
            0x12 number: &'a [u8] => "Forwarding number.",
            0x13 timeout: u8 => "No-answer timeout in seconds.",
            0x14 address: extended::Plan => "Forwarding address type and plan.",
        }
    }
}

impl ServiceRequest<'_> {
    /// Select a supplementary service, omitting any forwarding target.
    pub const fn new(change: Change) -> Self {
        Self {
            change,
            classes: None,
            number: None,
            timeout: None,
            address: None,
        }
    }
}

structure! {
    /// Supplementary service state.
    #[derive(Debug)]
    Status {
        active: u8 => "Active status.",
        provisioned: u8 => "Provisioning status.",
    }
}

fields! {
    /// Supplementary service reply.
    #[derive(Debug, Default)]
    ServiceStatus {
        required {}
        optional { 0x15 status: Status => "Service state." }
    }
}

fields! {
    /// Call waiting classes.
    #[derive(Debug, Default)]
    Waiting {
        required {}
        optional { 0x10 classes: u8 => "Service class mask." }
    }
}

structure! {
    /// Encoded USSD or alpha identifier.
    Payload<'a> {
        encoding: u8 => "Data coding scheme.",
        data: Short<'a> => "Encoded bytes.",
    }
}

fields! {
    /// USSD message.
    Ussd<'a> {
        required { 0x01 payload: Payload<'a> => "Message data." }
        optional {}
    }
}

fields! {
    /// USSD command result.
    #[derive(Default)]
    UssdReply<'a> {
        required {}
        optional {
            0x10 failure: u16 => "Failure cause.",
            0x11 alpha: Payload<'a> => "Alpha identifier.",
            0x12 payload: Payload<'a> => "Response message.",
            0x13 control: u8 => "Call control result.",
            0x14 id: u8 => "Call identifier.",
            0x15 service: u8 => "Supplementary service selected by call control.",
            0x16 unicode: Sequence<'a, u16> => "Response code units.",
        }
    }
}

fields! {
    /// Network-initiated USSD interaction.
    UssdPrompt<'a> {
        required { 0x01 action: u8 => "User action request." }
        optional {
            0x10 payload: Payload<'a> => "USSD message.",
            0x11 unicode: Sequence<'a, u16> => "Message code units.",
        }
    }
}

fields! {
    /// Asynchronous USSD completion.
    #[derive(Default)]
    UssdResult<'a> {
        required {}
        optional {
            0x10 error: u16 => "Service error.",
            0x11 failure: u16 => "Failure cause.",
            0x12 payload: Payload<'a> => "USSD message.",
            0x13 alpha: Payload<'a> => "Alpha identifier.",
            0x14 unicode: Sequence<'a, u16> => "Message code units.",
        }
    }
}

structure! {
    /// One continuous DTMF tone.
    Digit {
        id: u8 => "Call identifier.",
        digit: u8 => "Tone code.",
    }
}

structure! {
    /// Burst DTMF sequence.
    Digits<'a> {
        id: u8 => "Call identifier.",
        digits: Short<'a> => "Tone codes.",
    }
}

fields! {
    /// Burst DTMF request.
    Burst<'a> {
        required { 0x01 sequence: Digits<'a> => "Sequence and call." }
        optional {}
    }
}

fields! {
    /// Continuous DTMF request.
    Tone {
        required { 0x01 tone: Digit => "Tone and call." }
        optional {}
    }
}

fields! {
    /// Voice configuration selector.
    #[derive(Debug, Default)]
    Query {
        required {}
        optional {
            0x10 auto_answer: bool => "Auto answer.",
            0x11 air: bool => "Air time.",
            0x12 roaming: bool => "Roaming time.",
            0x13 tty: bool => "Text telephone mode.",
            0x14 preferred: bool => "Preferred service options.",
            0x15 amr: bool => "AMR capabilities.",
            0x16 privacy: bool => "Privacy setting.",
            0x17 nam: u8 => "Number assignment module.",
            0x18 domain: bool => "Voice domain.",
        }
    }
}

structure! {
    /// Voice timer.
    #[derive(Debug)]
    Timer {
        nam: u8 => "Number assignment module.",
        elapsed: u32 => "Elapsed time.",
    }
}

structure! {
    /// Voice service options.
    #[derive(Debug)]
    Options {
        nam: u8 => "Number assignment module.",
        evrc: u8 => "Enhanced variable rate capability.",
        page: u16 => "Home paging service option.",
        home: u16 => "Home outgoing service option.",
        roaming: u16 => "Roaming outgoing service option.",
    }
}

structure! {
    /// Adaptive multirate codec support.
    #[derive(Debug)]
    Amr {
        gsm: u8 => "GSM capabilities.",
        wcdma: u8 => "WCDMA capabilities.",
    }
}

fields! {
    /// Voice service configuration.
    #[derive(Debug, Default)]
    Configuration {
        required {}
        optional {
            0x10 auto_answer: u8 => "Auto answer status.",
            0x11 air: Timer => "Air time.",
            0x12 roaming: Timer => "Roaming time.",
            0x13 tty: u8 => "Text telephone mode.",
            0x14 preferred: Options => "Preferred service options.",
            0x15 amr: Amr => "Codec capabilities.",
            0x16 privacy: u8 => "Privacy setting.",
            0x17 domain: u8 => "Voice domain.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Select voice service notifications.
    Register 0x0003 (Indications => Empty)
    /// Discover supported requests.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Request an outgoing call.
    Dial 0x0020 (Number<'a> => Selected)
    /// Release a call.
    End 0x0021 (Id => Selected)
    /// Accept a call.
    Answer 0x0022 (Id => Selected)
    /// Send a DTMF sequence.
    SendBurst 0x0028 (Burst<'a> => Selected)
    /// Begin continuous DTMF.
    StartTone 0x0029 (Tone => Selected)
    /// Stop continuous DTMF.
    StopTone 0x002a (Id => Selected)
    /// Read the current call inventory.
    GetCalls 0x002f (Empty => Calls<'a>)
    /// Manage active and held calls.
    Manage 0x0031 (Management => Empty)
    /// Change supplementary service state.
    SetService 0x0033 (ServiceRequest<'a> => ServiceStatus)
    /// Read call waiting status.
    GetWaiting 0x0034 (Waiting => Waiting)
    /// Start a USSD exchange.
    Originate 0x003a (Ussd<'a> => UssdReply<'a>)
    /// Answer a USSD prompt.
    Respond 0x003b (Ussd<'a> => Empty)
    /// Cancel the pending USSD exchange.
    Cancel 0x003c (Empty => Empty)
    /// Read voice capabilities and settings.
    GetConfig 0x0041 (Query => Configuration)
    /// Start an asynchronous USSD exchange.
    Submit 0x0043 (Ussd<'a> => Empty)
}

notices! { SERVICE, 'a;
    /// Call inventory notification.
    CallsChanged 0x002e (Update<'a>)
    /// Supplementary service notification.
    Supplementary 0x0032 (ServiceEvent)
    /// Network released a USSD session.
    Released 0x003d (Empty)
    /// USSD message and user action.
    Prompt 0x003e (UssdPrompt<'a>)
    /// Deferred USSD result.
    Completed 0x0043 (UssdResult<'a>)
}
