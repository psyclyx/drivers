//! Circuit and IP calls, speech codec, supplementary and USSD events.
//!
//! The call inventory is global to the modem subscription. An acknowledgement
//! contains an identifier, while the independent service reports describe
//! the authoritative call state. Detaching this client does not hang up calls.
mod commands;
use crate::{
    Controller, Endpoint, Result, Timeouts,
    bits::Bits,
    controller::private::Service,
    error::{CHANGED, STATE},
};
use hw::{Bound, Diag};
use ipc::Packet;
use qmi::{
    Header, Kind, Message, ServiceError, ServiceResult, Status,
    packed::Sequence,
    radio::{Empty, Failure, Method, Notice, Reply},
    voice::{self, extended as ip, state},
};

/// USSD exchange phase.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Ussd {
    /// No active session.
    #[default]
    Idle,
    /// Originating a session or responding to a prompt.
    Waiting,
    /// The network requested input.
    Input,
}
/// Deferred USSD status. Reply text is available only during dispatch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UssdStatus {
    /// QMI error when supplied.
    pub error: Option<u16>,
    /// Network failure cause.
    pub failure: Option<u16>,
}
/// End of one call in an inventory report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ended {
    /// Modem call identifier.
    pub id: u8,
    /// Network disconnect reason.
    pub reason: Option<u16>,
}
/// Notifications. Addresses, digit sequences, names and message text remain borrowed.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Complete inventory, including terminal calls and optional party and media data.
    Calls(&'a voice::Update<'a>),
    /// Call waiting, hold, transfer or another supplementary notification.
    Supplementary(voice::ServiceEvent),
    /// USSD network release.
    Released,
    /// Incoming USSD message or prompt.
    Prompt(voice::UssdPrompt<'a>),
    /// Deferred USSD result.
    Completed(voice::UssdResult<'a>),
    /// Auxiliary cancellation result.
    Cancelled(Status),
    /// DTMF report.
    Dtmf(ip::Tones<'a>),
    /// Voice privacy change.
    Privacy(ip::Level),
    /// Modification request.
    Proposal(ip::Modification),
    /// Modification result.
    Modified(ip::Modification),
    /// Speech codec selection.
    Speech(ip::Codec),
    /// Handover transition.
    Handover(u32),
    /// One conference information fragment.
    Conference(ip::Xml<'a>),
    /// Unexpected notification or stale response.
    Other(Header),
}
#[derive(Clone, Copy)]
struct Target {
    command: u16,
    id: u8,
    stale: bool,
}
/// Active calls indexed by the full eight-bit service identifier.
/// Media arrays and remote party data stay in the event or response.
pub struct Calls {
    table: [Option<voice::Call>; 256],
    known: bool,
    dial: Option<u8>,
    end: Option<Ended>,
    tone: Option<u8>,
    codec: Option<ip::Codec>,
    handover: Option<u32>,
    proposal: Option<ip::Modification>,
    ussd: Ussd,
    result: Option<UssdStatus>,
    deferred: bool,
    subscription: Option<u8>,
    next_subscription: u8,
    selected: voice::Indications,
    next: voice::Indications,
    target: Option<Target>,
    inventory_changed: bool,
    ussd_changed: bool,
    previous: Ussd,
}
impl Default for Calls {
    fn default() -> Self {
        Self {
            table: [None; 256],
            known: false,
            dial: None,
            end: None,
            tone: None,
            codec: None,
            handover: None,
            proposal: None,
            ussd: Ussd::Idle,
            result: None,
            deferred: false,
            subscription: None,
            next_subscription: 0,
            selected: voice::Indications::default(),
            next: voice::Indications::default(),
            target: None,
            inventory_changed: false,
            ussd_changed: false,
            previous: Ussd::Idle,
        }
    }
}
impl Calls {
    /// Last acknowledged event selection.
    pub const fn subscriptions(&self) -> voice::Indications {
        self.selected
    }
    /// Explicit subscription association.
    pub const fn binding(&self) -> Option<u8> {
        self.subscription
    }
    /// Whether a complete inventory has been received.
    pub const fn synchronized(&self) -> bool {
        self.known
    }
    /// Live calls in increasing identifier order. Terminal entries are excluded.
    pub fn iter(&self) -> impl Iterator<Item = voice::Call> + '_ {
        self.table.iter().copied().flatten()
    }
    /// One live call.
    pub const fn call(&self, id: u8) -> Option<voice::Call> {
        self.table[id as usize]
    }
    /// Assigned outgoing identifier pending its first inventory.
    pub const fn dialing(&self) -> Option<u8> {
        self.dial
    }
    /// Last explicitly reported terminal call.
    pub const fn ended(&self) -> Option<Ended> {
        self.end
    }
    /// Call on which this client started a continuous tone.
    pub const fn tone(&self) -> Option<u8> {
        self.tone
    }
    /// Most recent speech codec observation.
    pub const fn codec(&self) -> Option<ip::Codec> {
        self.codec
    }
    /// Last network handover state.
    pub const fn handover(&self) -> Option<u32> {
        self.handover
    }
    /// Unresolved media change proposal.
    pub const fn proposal(&self) -> Option<ip::Modification> {
        self.proposal
    }
    /// Interactive USSD state.
    pub const fn ussd(&self) -> Ussd {
        self.ussd
    }
    /// Status of the last deferred USSD result.
    pub const fn result(&self) -> Option<UssdStatus> {
        self.result
    }
    fn accepts(&self, id: u8, command: u16) -> bool {
        if !self.known || command == ip::GetCall::ID {
            return true;
        }
        let Some(call) = self.call(id) else {
            return self.dial == Some(id) && command == voice::End::ID;
        };
        match command {
            voice::Answer::ID => matches!(
                call.state,
                state::INCOMING | state::WAITING | state::SETUP | state::PRE_ALERTING
            ),
            voice::StartTone::ID | voice::SendBurst::ID => call.state == state::ACTIVE,
            _ => true,
        }
    }
    fn stage(&mut self, id: u8, command: u16) -> Result<()> {
        if !self.accepts(id, command) {
            return Err(STATE);
        }
        self.target = Some(Target {
            command,
            id,
            stale: false,
        });
        Ok(())
    }
    fn inventory(
        &mut self,
        calls: Sequence<'_, voice::Call>,
        reasons: Option<Sequence<'_, ip::EndReason>>,
    ) -> ServiceResult<()> {
        let mut seen = Bits::default();
        if calls.iter().any(|v| !seen.insert(v.id)) {
            return Err(ServiceError::Value(1));
        }
        self.table.fill(None);
        for call in calls.iter() {
            if call.state == state::ENDED {
                self.end = Some(Ended {
                    id: call.id,
                    reason: reasons
                        .and_then(|items| items.iter().find(|r| r.id == call.id))
                        .map(|r| r.cause),
                });
            } else {
                self.table[usize::from(call.id)] = Some(call);
            }
        }
        self.inventory_changed = true;
        self.known = true;
        self.dial = None;
        if let Some(t) = self.target
            && self.call(t.id).is_none()
        {
            self.target = Some(Target { stale: true, ..t });
        }
        if self
            .tone
            .is_some_and(|id| self.call(id).is_none_or(|call| call.state != state::ACTIVE))
        {
            self.tone = None;
        }
        if self.proposal.is_some_and(|v| self.call(v.id).is_none()) {
            self.proposal = None;
        }
        if self
            .codec
            .is_some_and(|v| v.id.is_some_and(|id| self.call(id).is_none()))
            || self.iter().next().is_none()
        {
            self.codec = None;
        }
        Ok(())
    }
    fn release(&mut self) {
        self.ussd = Ussd::Idle;
        self.ussd_changed = true;
        self.deferred = false;
    }
}
impl Endpoint for Calls {
    const SERVICE: u32 = voice::SERVICE;
    type Event<'a> = Event<'a>;
}
impl Service for Calls {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn active(&self) -> bool {
        self.tone.is_some() || self.ussd != Ussd::Idle
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        self.deferred.then_some(t.control)
    }
    fn allows(&self, id: u16) -> bool {
        match id {
            voice::Submit::ID | voice::Originate::ID => self.ussd == Ussd::Idle && !self.deferred,
            voice::Respond::ID => self.ussd == Ussd::Input,
            voice::Cancel::ID => self.ussd != Ussd::Idle || self.deferred,
            ip::Bind::ID => !self.active() && !self.deferred && self.dial.is_none(),
            voice::StartTone::ID => self.tone.is_none(),
            _ => true,
        }
    }
    fn before_send(&self, id: u16) -> Result<()> {
        if !self.allows(id)
            || self
                .target
                .is_some_and(|t| t.command == id && (t.stale || !self.accepts(t.id, id)))
        {
            return Err(CHANGED);
        }
        Ok(())
    }
    fn cancelled(&mut self, _id: u16) {
        self.target = None;
    }
    fn sent(&mut self, key: Header) {
        self.target = self.target.filter(|t| t.command == key.id);
        self.inventory_changed = false;
        self.ussd_changed = false;
        self.previous = self.ussd;
        if matches!(
            key.id,
            voice::Submit::ID | voice::Originate::ID | voice::Respond::ID
        ) {
            self.ussd = Ussd::Waiting;
            self.result = None;
            if key.id == voice::Submit::ID {
                self.deferred = true;
            }
        }
    }
    fn rejected(&mut self, id: u16, _f: Failure<'_>) -> Result<()> {
        if matches!(
            id,
            voice::Submit::ID | voice::Originate::ID | voice::Respond::ID
        ) && !self.ussd_changed
        {
            self.ussd = self.previous;
        }
        if id == voice::Submit::ID {
            self.deferred = false;
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        side: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if side.is_some_and(|k| msg.header.matches(k)) {
            let status = match voice::Cancel.reply(msg)? {
                Reply::Success(_) => {
                    self.release();
                    Status::OK
                }
                Reply::Rejected(f) => f.status,
            };
            notify(Event::Cancelled(status));
            return Ok(());
        }
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        match msg.header.id {
            voice::CallsChanged::ID => {
                let v = voice::CallsChanged.read(msg)?;
                self.inventory(v.calls, v.reasons)?;
                notify(Event::Calls(&v));
            }
            voice::Supplementary::ID => {
                notify(Event::Supplementary(voice::Supplementary.read(msg)?));
            }
            voice::Released::ID => {
                voice::Released.read(msg)?;
                self.release();
                notify(Event::Released);
            }
            voice::Prompt::ID => {
                let v = voice::Prompt.read(msg)?;
                self.ussd_changed = true;
                self.ussd = if v.action == voice::ACTION_REQUIRED {
                    Ussd::Input
                } else {
                    Ussd::Idle
                };
                notify(Event::Prompt(v));
            }
            voice::Completed::ID => {
                let v = voice::Completed.read(msg)?;
                if self.deferred {
                    self.ussd_changed = true;
                    self.deferred = false;
                    self.result = Some(UssdStatus {
                        error: v.error,
                        failure: v.failure,
                    });
                    if self.ussd != Ussd::Input || v.error.is_some_and(|code| code != 0) {
                        self.ussd = Ussd::Idle;
                    }
                    notify(Event::Completed(v));
                } else {
                    notify(Event::Other(msg.header));
                }
            }
            ip::Dtmf::ID => notify(Event::Dtmf(ip::Dtmf.read(msg)?)),
            ip::PrivacyChanged::ID => notify(Event::Privacy(ip::PrivacyChanged.read(msg)?.call)),
            ip::ModifyRequested::ID => {
                let v = ip::ModifyRequested.read(msg)?;
                if !self.known || self.call(v.id).is_some() {
                    self.proposal = Some(v);
                }
                notify(Event::Proposal(v));
            }
            ip::Modified::ID => {
                let v = ip::Modified.read(msg)?;
                if self.proposal.is_some_and(|old| old.id == v.id) {
                    self.proposal = None;
                }
                if v.failure.is_none_or(|reason| reason == 0)
                    && let (Some(kind), Some(call)) =
                        (v.kind, self.table[usize::from(v.id)].as_mut())
                {
                    call.kind = kind;
                }
                notify(Event::Modified(v));
            }
            ip::Speech::ID => {
                let v = ip::Speech.read(msg)?;
                if !self.known || v.id.is_none_or(|id| self.call(id).is_some()) {
                    self.codec = Some(v);
                }
                notify(Event::Speech(v));
            }
            ip::Handover::ID => {
                let v = ip::Handover.read(msg)?;
                self.handover = Some(v.state);
                notify(Event::Handover(v.state));
            }
            ip::Conference::ID => notify(Event::Conference(ip::Conference.read(msg)?)),
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Calls, T, R> {
    /// Request cancellation of an active USSD exchange without displacing
    /// a pending primary reply. An accepted cancellation produces
    /// [`Event::Cancelled`] independently of [`voice::Released`].
    pub fn cancel_ussd<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<Option<Header>> {
        if !self.checked(p, h)?.allows(voice::Cancel::ID) {
            return Err(STATE);
        }
        let mut bytes = [0; 7];
        self.auxiliary(p, h, voice::Cancel, Empty, &mut bytes)
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::solver(kissat)]
fn known_call_tone_follows_active_state() {
    let id = kani::any::<u8>();
    let call_state = kani::any();
    let mut client = Calls {
        known: true,
        ..Default::default()
    };
    client.table[usize::from(id)] = Some(voice::Call {
        id,
        state: call_state,
        kind: 0,
        direction: 1,
        mode: 4,
        multipart: 0,
        line: 0,
    });
    assert_eq!(
        client.accepts(id, voice::StartTone::ID),
        call_state == state::ACTIVE
    );
    assert!(!client.accepts(id.wrapping_add(1), voice::StartTone::ID));
    assert_eq!(
        client.accepts(id, voice::StartTone::ID),
        client.accepts(id, voice::SendBurst::ID)
    );
}
