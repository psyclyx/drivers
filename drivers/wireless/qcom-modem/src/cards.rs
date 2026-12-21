//! UIM card sessions, physical mappings, application commands, logical
//! channels, deferred file operations and long APDU responses.
//!
//! The host supplies all card data. No automatic PIN attempts, card
//! challenges, refresh decisions or command retries occur here.
mod apdu;
mod commands;
mod inventory;
mod response;
use crate::{
    Controller, Endpoint, Error, Fault, Key, Result, Timeouts,
    bits::Bits,
    controller::private::Service,
    error::{CHANGED, CONFIG, MISMATCH, STATE, frame},
    pending::Tracker,
};
pub use apdu::{Apdu, Delivery};
use hw::{Bound, Diag};
use inventory::index;
pub use inventory::{Logical, SLOTS, Selected};
use ipc::Packet;
use qmi::{
    Header, Kind, Message, ServiceResult, Status,
    radio::{Failure, Method, Notice},
    uim::{self, card, channel, extended as ext, file, pin},
};
use response::Assembly;
pub use response::{Disposition, Reception};

/// Output data from a matched deferred card command.
#[derive(Clone, Copy)]
pub enum Data<'a> {
    /// Transparent file data.
    File(ext::Content<'a>),
    /// Record data.
    Records(ext::Read<'a>),
    /// Result of a record or transparent file update.
    Written(ext::Written),
    /// Security attributes and file metadata.
    Attributes(ext::FileInfo<'a>),
    /// Outcome and remaining card attempts.
    Pin(ext::Pin),
    /// Card authentication response.
    Authentication(ext::Auth<'a>),
}
/// Unsolicited card traffic.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Logical card and application inventory.
    Cards(card::Status<'a>),
    /// Physical slot inventory.
    Slots(card::Slots<'a>),
    /// A card refresh event. The caller supplies votes and completion.
    Refresh(file::Refresh<'a>),
    /// The card or another host closed a session.
    Closed(ext::Closed<'a>),
    /// A correlated deferred result.
    Done(Key, Data<'a>),
    /// A stale completion was ignored.
    Stale(Key),
    /// One long APDU segment.
    Fragment(ext::Part<'a>, Disposition),
    /// Auxiliary refresh response.
    RefreshReply(Header, Status),
    /// Unrecognized or uncorrelated traffic.
    Other(Header),
}
#[derive(Clone, Copy)]
struct Target {
    key: Key,
    slot: Option<u8>,
    channel: Option<u8>,
    stale: bool,
}
/// User identity module state. The ordinary command path needs no
/// additional buffers. Use [`Self::with_apdu`] for in-driver reassembly.
#[derive(Default)]
pub struct Cards<'a> {
    logical: [Option<Logical>; SLOTS],
    physical: [Option<u8>; SLOTS],
    selected: [Option<Selected>; 4],
    channels: [Bits; SLOTS],
    closed: Bits,
    tracker: Tracker,
    target: Option<Target>,
    assembly: Assembly<'a>,
    apdu_slot: Option<u8>,
    mask: Option<u32>,
    next_mask: u32,
    status: Option<uim::Status>,
    remaining: Option<pin::Remaining>,
    refresh: Option<(u8, u8)>,
    inventory_changed: bool,
    new_slots: bool,
}
impl<'a> Cards<'a> {
    /// Supply separate data and receipt buffers. The receipt buffer holds
    /// one bit per payload byte. Both are erased on reset, reuse and drop.
    pub fn with_apdu(data: &'a mut [u8], coverage: &'a mut [u8]) -> Result<Self> {
        Ok(Self {
            assembly: Assembly::new(data, coverage)?,
            ..Self::default()
        })
    }
    /// Event mask acknowledged by the modem.
    pub const fn subscriptions(&self) -> Option<u32> {
        self.mask
    }
    /// Active file, PIN or authentication completion.
    pub const fn pending(&self) -> Option<Key> {
        self.tracker.pending
    }
    /// Most recent matched completion key.
    pub fn completed(&self) -> Option<Key> {
        self.tracker.outcome.map(|r| r.key)
    }
    /// Most recently reported card status words.
    pub const fn status(&self) -> Option<uim::Status> {
        self.status
    }
    /// Attempts remaining according to the most recent PIN command.
    pub const fn remaining(&self) -> Option<pin::Remaining> {
        self.remaining
    }
    /// Last refresh stage and mode.
    pub const fn refresh(&self) -> Option<(u8, u8)> {
        self.refresh
    }
    /// State of long APDU reassembly.
    pub const fn reception(&self) -> Reception {
        self.assembly.state
    }
    /// Borrow a complete long APDU including the final two card status bytes.
    pub fn response(&self) -> Option<channel::Response<'_>> {
        self.assembly.response()
    }
    fn stage(
        &mut self,
        id: u16,
        slot: Option<u8>,
        channel: Option<u8>,
        token: Option<u32>,
    ) -> Result<()> {
        if slot.is_some_and(|n| index(n).is_none()) {
            return Err(CONFIG);
        }
        self.target = Some(Target {
            key: Key::new(id, token),
            slot,
            channel,
            stale: false,
        });
        Ok(())
    }
    fn current(&self) -> Result<Target> {
        let v = self.target.ok_or(STATE)?;
        if v.stale {
            return Err(CHANGED);
        }
        Ok(v)
    }
    fn invalidate(&mut self, slot: Option<u8>) {
        if let Some(t) = &mut self.target
            && (slot.is_none() || t.slot.is_none() || slot == t.slot)
        {
            t.stale = true;
            self.tracker = Tracker::default();
            self.status = None;
            self.remaining = None;
        }
        if slot.is_none() || self.apdu_slot == slot {
            self.assembly.clear();
            self.apdu_slot = None;
        }
    }
    fn response_apdu(&mut self, r: channel::Response<'_>) -> Result<()> {
        self.current()?;
        if r.data.is_some() && r.split().is_none() {
            return Err(MISMATCH);
        }
        if let Some(key) = r.long {
            if r.data.is_some() {
                return Err(MISMATCH);
            }
            self.assembly.announce(key)?;
            self.status = self
                .response()
                .and_then(channel::Response::split)
                .map(|(_, s)| s);
        } else {
            self.assembly.clear();
            self.status = r.split().map(|(_, s)| s);
        }
        Ok(())
    }
    fn done(
        &mut self,
        id: u16,
        token: u32,
        status: Option<uim::Status>,
        data: Data<'_>,
        notify: &mut impl FnMut(Event<'_>),
    ) {
        let key = Key::new(id, Some(token));
        if self.tracker.complete(key, 0) {
            self.status = status;
            if let Data::Pin(p) = data {
                self.remaining = p.remaining;
            }
            notify(Event::Done(key, data));
        } else {
            notify(Event::Stale(key));
        }
    }
    fn closed(&mut self, event: ext::Closed<'_>) {
        if let (Some(slot), Some(channel)) = (index(event.slot), event.channel) {
            self.channels[slot].remove(channel);
            if let Some(t) = self.target.filter(|t| t.slot == Some(event.slot)) {
                if matches!(t.key.id, uim::OpenChannel::ID | uim::LogicalChannel::ID)
                    && t.channel.is_none()
                {
                    self.closed.insert(channel);
                }
                if t.key.id == uim::SendApdu::ID && t.channel == Some(channel) {
                    self.invalidate(t.slot);
                }
            }
        }
    }
    fn refreshing(&mut self, v: file::Refresh<'_>) {
        if let Some(event) = v.event {
            self.refresh = Some((event.stage, event.mode));
            if event.stage == 1 && event.mode != 3 {
                if let Some(slot) = self.slot(event.session).and_then(index) {
                    self.destroy(slot);
                } else {
                    for i in 0..SLOTS {
                        self.destroy(i);
                    }
                    self.invalidate(None);
                }
                self.inventory_changed = true;
            }
        }
    }
}
impl Endpoint for Cards<'_> {
    const SERVICE: u32 = uim::SERVICE;
    type Event<'a> = Event<'a>;
}
impl Service for Cards<'_> {
    fn reset(&mut self) {
        self.assembly.clear();
        let storage = core::mem::take(&mut self.assembly);
        *self = Self {
            assembly: storage,
            ..Self::default()
        };
    }
    fn active(&self) -> bool {
        self.channels.iter().any(|b| b.any())
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        (self.pending().is_some() || self.assembly.waiting()).then_some(t.control)
    }
    fn allows(&self, _id: u16) -> bool {
        self.pending().is_none() && !self.assembly.waiting()
    }
    fn before_send(&self, id: u16) -> Result<()> {
        if self.target.is_some_and(|t| t.key.id == id && t.stale) {
            return Err(CHANGED);
        }
        if !self.allows(id) {
            return Err(STATE);
        }
        Ok(())
    }
    fn cancelled(&mut self, _id: u16) {
        self.target = None;
    }
    fn sent(&mut self, request: Header) {
        self.inventory_changed = false;
        self.new_slots = false;
        self.closed = Bits::default();
        self.target = self.target.filter(|t| t.key.id == request.id);
        if let Some(t) = self.target {
            self.status = None;
            self.remaining = None;
            self.tracker = Tracker::default();
            if t.key.token.is_some() {
                self.tracker.start(t.key);
            }
            if request.id == uim::SendApdu::ID {
                self.apdu_slot = t.slot;
                self.assembly.start();
            }
        }
    }
    fn rejected(&mut self, id: u16, f: Failure<'_>) -> Result<()> {
        if self.target.is_none() {
            return Ok(());
        }
        self.current()?;
        self.tracker.reject()?;
        match id {
            uim::SetProtection::ID
            | uim::VerifyPin::ID
            | uim::UnblockPin::ID
            | uim::ChangePin::ID => {
                let r = f.detail::<pin::Result>().map_err(frame)?;
                self.remaining = r.remaining;
                self.status = r.status;
            }
            uim::SendApdu::ID => self.response_apdu(f.detail().map_err(frame)?)?,
            uim::OpenChannel::ID | uim::LogicalChannel::ID => {
                self.status = f.detail::<channel::Opened<'_>>().map_err(frame)?.status;
            }
            _ => (),
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        side: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if let Some(key) = side.filter(|k| msg.header.matches(*k)) {
            if key.id == ext::RefreshOk::ID {
                ext::RefreshOk.reply(msg)?;
            } else {
                uim::CompleteRefresh.reply(msg)?;
            }
            notify(Event::RefreshReply(key, msg.status()?));
            return Ok(());
        }
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        let id = msg.header.id;
        macro_rules! finish {
            ($event:ident,$value:ident) => {{
                let r = ext::$event.read(msg)?;
                self.done(id, r.token, r.status, Data::$value(r), notify);
            }};
        }
        match id {
            uim::CardChanged::ID => {
                let r = uim::CardChanged.read(msg)?;
                self.inventory(r)?;
                self.inventory_changed = true;
                notify(Event::Cards(r));
            }
            uim::SlotChanged::ID => {
                let r = uim::SlotChanged.read(msg)?;
                self.mapping(r)?;
                self.new_slots = true;
                self.inventory_changed = true;
                notify(Event::Slots(r));
            }
            uim::Refresh::ID => {
                let r = uim::Refresh.read(msg)?;
                self.refreshing(r);
                notify(Event::Refresh(r));
            }
            ext::SessionClosed::ID => {
                let r = ext::SessionClosed.read(msg)?;
                self.closed(r);
                notify(Event::Closed(r));
            }
            ext::ApduPart::ID => {
                let part = ext::ApduPart.read(msg)?.part;
                let seen = self.assembly.part(part)?;
                if seen == Disposition::Complete {
                    self.status = self
                        .response()
                        .and_then(channel::Response::split)
                        .map(|(_, s)| s);
                }
                notify(Event::Fragment(part, seen));
            }
            ext::FileRead::ID => finish!(FileRead, File),
            ext::RecordRead::ID => {
                let r = ext::RecordRead.read(msg)?;
                if r.additional.is_some_and(|v| v.records().is_none()) {
                    return Err(qmi::ServiceError::Value(18));
                }
                self.done(id, r.token, r.status, Data::Records(r), notify);
            }
            ext::FileWritten::ID => finish!(FileWritten, Written),
            ext::RecordWritten::ID => finish!(RecordWritten, Written),
            ext::FileAttributes::ID => finish!(FileAttributes, Attributes),
            ext::ProtectionSet::ID => finish!(ProtectionSet, Pin),
            ext::PinVerified::ID => finish!(PinVerified, Pin),
            ext::PinChanged::ID => finish!(PinChanged, Pin),
            ext::PinUnblocked::ID => finish!(PinUnblocked, Pin),
            ext::AuthDone::ID => finish!(AuthDone, Authentication),
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Cards<'_>, T, R> {
    /// Wipe long APDU storage once the response has been consumed.
    /// Use [`Controller::clear`] separately for the packet buffers.
    pub fn clear_apdu(&mut self) -> Result<()> {
        if self.pending().is_some() || self.device.assembly.waiting() {
            return Err(STATE);
        }
        self.device.assembly.clear();
        self.device.apdu_slot = None;
        Ok(())
    }
    /// Try to send a refresh vote while another operation is outstanding.
    /// Use the session supplied by the refresh event. The reply arrives via
    /// [`Event::RefreshReply`] and does not replace the primary transaction.
    pub fn vote<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        decision: ext::Vote<'_>,
        scratch: &mut [u8],
    ) -> Result<Option<Header>> {
        self.auxiliary(p, h, ext::RefreshOk, decision, scratch)
    }
    /// Report refresh completion as an auxiliary transaction.
    pub fn refresh_done<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        decision: file::Complete<'_>,
        scratch: &mut [u8],
    ) -> Result<Option<Header>> {
        self.auxiliary(p, h, uim::CompleteRefresh, decision, scratch)
    }
    /// Validate a reassembled result before passing its data to an application.
    pub fn long_response(&self) -> Result<channel::Response<'_>> {
        match self.device.reception() {
            Reception::Ready(_) => self.device.response().ok_or(MISMATCH),
            Reception::Invalid(_) => Err(Error::Device(Fault::Conflict)),
            Reception::Streaming(_) => Err(Error::Device(Fault::Overflow)),
            _ => Err(STATE),
        }
    }
}
