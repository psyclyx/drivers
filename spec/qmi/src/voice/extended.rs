//! Additional call, line and media controls. Wire reference:
//! GobiConnectionMgmtAPIStructs.h and GobiConnectionMgmtAPIEnums.h.
use super::{Change, Id, Options, Payload, SERVICE, Selected, Status, Timer};
use crate::{
    packed::Sequence,
    radio::{Empty, Long, Short, fields, methods, notices, structure},
};
/// Voice over IP.
pub const VOIP: u8 = 2;
/// Video over IP.
pub const VIDEO: u8 = 3;
/// Mobile-originated media.
pub const TX: u64 = 1;
/// Mobile-terminated media.
pub const RX: u64 = 2;
structure! {
    /// User-to-user signaling.
    Uus<'a> {
        kind: u8 => "Signaling type.",
        coding: u8 => "Coding scheme.",
        data: Short<'a> => "User data.",
    }
}

structure! {
    /// Presentation and name.
    Caller<'a> {
        presentation: u8 => "Presentation.",
        coding: u8 => "Coding scheme.",
        data: Short<'a> => "Name bytes.",
    }
}

structure! {
    /// Caller name for an inventory entry.
    Name<'a> {
        id: u8 => "Call identifier.",
        caller: Caller<'a> => "Presented name.",
    }
}

structure! {
    /// Terminal cause.
    #[derive(Debug, PartialEq, Eq)]
    EndReason {
        id: u8 => "Call identifier.",
        cause: u16 => "Network end reason.",
    }
}

structure! {
    /// Media direction by call.
    #[derive(Debug, PartialEq, Eq)]
    Media {
        id: u8 => "Call identifier.",
        mask: u64 => "TX and RX flags.",
    }
}

structure! {
    /// Session initiation protocol address.
    Uri<'a> {
        id: u8 => "Call identifier.",
        uri: Short<'a> => "URI bytes.",
    }
}

structure! {
    /// Single-radio voice call continuity.
    #[derive(Debug)]
    Continuity {
        id: u8 => "Call identifier.",
        srvcc: bool => "Single-radio handover.",
    }
}

structure! {
    /// Continuity handover parent.
    #[derive(Debug)]
    Parent {
        id: u8 => "Call identifier.",
        parent: u8 => "Previous call identifier.",
        cleared: bool => "Parent already cleared.",
    }
}

structure! {
    /// Number type and numbering plan.
    #[derive(Debug)]
    Plan {
        kind: u8 => "Number type.",
        plan: u8 => "Numbering plan.",
    }
}

structure! {
    /// Remote party presentation.
    Address<'a> {
        presentation: u8 => "Presentation indicator.",
        digits: Short<'a> => "Party address.",
    }
}

structure! {
    /// Connected party address.
    Connected<'a> {
        presentation: u8 => "Presentation indicator.",
        screening: u8 => "Screening indicator.",
        plan: Plan => "Numbering format.",
        digits: Short<'a> => "Address bytes.",
    }
}

structure! {
    /// Brief call information.
    #[derive(Debug, PartialEq, Eq)]
    State {
        id: u8 => "Call identifier.",
        state: u8 => "Current call state.",
        kind: u8 => "Call type.",
        direction: u8 => "Originating or terminating.",
        mode: u8 => "Bearer technology.",
    }
}

fields! {
    /// Information on one call.
    #[derive(Default)]
    Info<'a> {
        required {}
        optional {
            0x10 call: State => "Call state.",
            0x11 remote: Address<'a> => "Remote party.",
            0x12 option: u16 => "Service option.",
            0x13 privacy: u8 => "Voice privacy.",
            0x14 provisioning: u8 => "Over-the-air provisioning status.",
            0x15 name: Caller<'a> => "Remote party name.",
            0x16 signaling: Uus<'a> => "User-to-user signaling.",
            0x17 alert: u8 => "Alerting type.",
            0x18 alpha: Payload<'a> => "Alpha identifier.",
            0x19 connected: Connected<'a> => "Connected party number.",
            0x1a diagnostic: Short<'a> => "Diagnostic bytes.",
            0x1b pattern: u32 => "Alerting pattern.",
            0x1c audio: u64 => "Audio direction mask.",
            0x1d video: u64 => "Video direction mask.",
            0x1e sharing: u32 => "Video sharing variant.",
            0x1f uri: &'a [u8] => "SIP URI.",
            0x20 srvcc: bool => "Single-radio voice call continuity.",
        }
    }
}

fields! {
    /// Dial refusal and supplementary service information.
    #[derive(Default)]
    DialDetails<'a> {
        required {}
        optional {
            0x10 id: u8 => "Call identifier.",
            0x11 alpha: Payload<'a> => "Alpha identifier.",
            0x12 control: u8 => "Call control action.",
            0x13 service: Change => "Supplementary service and reason.",
            0x14 cause: u16 => "End reason.",
        }
    }
}

fields! {
    /// Answer or decline an incoming call.
    #[derive(Default)]
    Answer<'a> {
        required { 0x01 id: u8 => "Call identifier." }
        optional {
            0x10 kind: u8 => "Call type.",
            0x11 audio: u64 => "Audio direction mask.",
            0x12 video: u64 => "Video direction mask.",
            0x13 presentation: u32 => "Presentation indicator.",
            0x14 sharing: &'a [u8] => "Video sharing attributes.",
            0x15 reject: bool => "Decline the call.",
        }
    }
}

fields! {
    /// IP call management.
    #[derive(Default)]
    Management<'a> {
        required { 0x01 action: u8 => "IP supplementary service." }
        optional {
            0x10 id: u8 => "Selected call.",
            0x11 kind: u8 => "Call type.",
            0x12 audio: u64 => "Audio direction mask.",
            0x13 video: u64 => "Video direction mask.",
            0x14 uri: &'a [u8] => "SIP URI.",
        }
    }
}

fields! {
    /// IP call update.
    #[derive(Debug, Default)]
    Managed {
        required {}
        optional {
            0x10 id: u8 => "Call identifier.",
            0x11 failure: u16 => "Failure cause.",
            0x12 participants: u8 => "Conference size.",
        }
    }
}

fields! {
    /// Calling or connected line identity service.
    #[derive(Default)]
    Identity<'a> {
        required {}
        optional {
            0x10 status: Status => "Provisioning and activation.",
            0x11 failure: u16 => "Supplementary service failure.",
            0x12 alpha: Payload<'a> => "Alpha identifier.",
            0x13 control: u8 => "Call control result.",
            0x14 id: u8 => "Call identifier.",
            0x15 service: Change => "Supplementary service selector.",
        }
    }
}

fields! {
    /// Call forwarding query.
    #[derive(Debug)]
    Filter {
        required { 0x01 reason: u8 => "Forwarding mode." }
        optional { 0x10 classes: u8 => "Service classes." }
    }
}

structure! {
    /// Call forwarding rule.
    Rule<'a> {
        active: bool => "Service active.",
        classes: u8 => "Service classes.",
        number: Short<'a> => "Destination.",
        timeout: u8 => "No-answer duration in seconds.",
    }
}

structure! {
    /// Call forwarding rule with address formatting.
    Detailed<'a> {
        active: bool => "Service active.",
        classes: u8 => "Service classes.",
        timeout: u8 => "No-answer duration in seconds.",
        number: Connected<'a> => "Destination.",
    }
}

fields! {
    /// Call forwarding information.
    #[derive(Default)]
    Forwarding<'a> {
        required {}
        optional {
            0x10 rules: Sequence<'a, Rule<'a>> => "Forwarding rules.",
            0x11 failure: u16 => "Failure cause.",
            0x12 alpha: Payload<'a> => "Alpha identifier.",
            0x13 control: u8 => "Call control result.",
            0x14 id: u8 => "Call identifier.",
            0x15 service: Change => "Supplementary service selector.",
            0x16 extended: Sequence<'a, Detailed<'a>> => "Rules with address formatting.",
        }
    }
}

fields! {
    /// Voice preferences to change.
    #[derive(Debug, Default)]
    Settings {
        required {}
        optional {
            0x10 auto_answer: bool => "Automatic answering.",
            0x11 air: Timer => "Air time.",
            0x12 roaming: Timer => "Roaming time.",
            0x13 tty: u8 => "TTY mode.",
            0x14 preferred: Options => "Service options.",
            0x15 domain: u8 => "Preferred voice domain.",
        }
    }
}

fields! {
    /// Settings for which the modem reported a write failure.
    #[derive(Debug, Default)]
    Failed {
        required {}
        optional {
            0x10 auto_answer: bool => "Automatic answering.",
            0x11 air: bool => "Air time.",
            0x12 roaming: bool => "Roaming time.",
            0x13 tty: bool => "TTY mode.",
            0x14 preferred: bool => "Service options.",
            0x15 domain: bool => "Preferred voice domain.",
        }
    }
}

fields! {
    /// Voice service binding.
    #[derive(Debug)]
    Subscription {
        required { 0x01 subscription: u8 => "Subscription index." }
        optional {}
    }
}

structure! {
    /// DTMF event.
    Signal<'a> {
        id: u8 => "Call identifier.",
        kind: u8 => "Digit event.",
        digits: Short<'a> => "Digits.",
    }
}

structure! {
    /// DTMF timing.
    #[derive(Debug)]
    Timing {
        width: u8 => "Pulse width selector.",
        interval: u8 => "Interdigit interval selector.",
    }
}

fields! {
    /// DTMF notification.
    Tones<'a> {
        required { 0x01 event: Signal<'a> => "Digits and event type." }
        optional { 0x10 timing: Timing => "Pulse timing." }
    }
}

structure! {
    /// Privacy setting of one call.
    #[derive(Debug)]
    Level {
        id: u8 => "Call identifier.",
        level: u8 => "Privacy level.",
    }
}

fields! {
    /// Privacy notification.
    #[derive(Debug)]
    Privacy {
        required { 0x01 call: Level => "Call and privacy level." }
        optional {}
    }
}

fields! {
    /// Call modification proposal or result.
    #[derive(Debug)]
    Modification {
        required { 0x01 id: u8 => "Call identifier." }
        optional {
            0x10 kind: u8 => "Call type.",
            0x11 audio: u64 => "Audio direction mask.",
            0x12 video: u64 => "Video direction mask.",
            0x13 failure: u16 => "Failure cause.",
        }
    }
}

fields! {
    /// Speech codec selection.
    #[derive(Debug, Default, PartialEq, Eq)]
    Codec {
        required {}
        optional {
            0x10 network: u32 => "Network mode.",
            0x11 codec: u32 => "Speech codec.",
            0x12 rate: u32 => "Sampling rate in Hz.",
            0x13 id: u8 => "Call identifier.",
        }
    }
}

fields! {
    /// Voice handover state.
    #[derive(Debug)]
    Transition {
        required { 0x01 state: u32 => "Start, fail, complete or cancel." }
        optional {}
    }
}

fields! {
    /// Conference information fragment.
    Xml<'a> {
        required {
            0x01 data: Long<'a> => "XML bytes.",
            0x02 sequence: u32 => "Fragment sequence.",
        }
        optional { 0x10 total: u32 => "Complete size in bytes." }
    }
}

methods! { SERVICE, 'a;
    /// Answer or reject with media attributes.
    Accept 0x0022 (Answer<'a> => Selected)
    /// Inspect one call.
    GetCall 0x0024 (Id => Info<'a>)
    /// Query calling line identification presentation.
    GetClip 0x0036 (Empty => Identity<'a>)
    /// Query calling line identification restriction.
    GetClir 0x0037 (Empty => Identity<'a>)
    /// Read forwarding rules.
    GetForwarding 0x0038 (Filter => Forwarding<'a>)
    /// Change voice preferences.
    SetConfig 0x0040 (Settings => Failed)
    /// Select the subscription.
    Bind 0x0044 (Subscription => Empty)
    /// Query connected line presentation.
    GetColp 0x004b (Empty => Identity<'a>)
    /// Query connected line restriction.
    GetColr 0x004c (Empty => Identity<'a>)
    /// Query calling name presentation.
    GetCnap 0x004d (Empty => Identity<'a>)
    /// Manage IP calls.
    ManageIp 0x004e (Management<'a> => Managed)
}

notices! { SERVICE, 'a;
    /// DTMF digits.
    Dtmf 0x002b (Tones<'a>)
    /// Call privacy setting.
    PrivacyChanged 0x002d (Privacy)
    /// Media change result.
    Modified 0x0051 (Modification)
    /// Media change proposal.
    ModifyRequested 0x0052 (Modification)
    /// Speech codec selection.
    Speech 0x0053 (Codec)
    /// Network transition.
    Handover 0x0054 (Transition)
    /// Conference status.
    Conference 0x0055 (Xml<'a>)
}
