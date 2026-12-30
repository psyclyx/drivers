//! Channel handshakes, remote intent credits and receive storage.
//! linux: qcom_glink_native.c, qcom_glink_create_local,
//! qcom_glink_create_remote, qcom_glink_handle_intent and qcom_glink_rx_data.
use crate::{
    Error, Fault, Invalid, Name, Result, Signals,
    fifo::{Frame, Message},
    memory::Memory,
    wire::{self, Command, Header},
};

/// State of both halves of a GLINK channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChannelState {
    /// Neither half open.
    Closed,
    /// Remote has sent OPEN and the client has yet to accept it.
    Offered,
    /// OPEN and OPEN_ACK exchange in progress.
    Opening,
    /// Both peers have acknowledged OPEN.
    Ready,
    /// Withdrawing both halves.
    Closing,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum Rx {
    Free,
    Offered,
    Receiving { got: usize, left: u32 },
    Ready { seq: u64, len: usize },
    Release,
}
/// One caller-owned receive buffer. GLINK calls a promise of such a
/// buffer an intent. The buffer stays reserved until the client consumes
/// the message and a completion is queued to the remote.
pub struct Slot<'a> {
    bytes: &'a mut [u8],
    base: bool,
    state: Rx,
}
impl<'a> Slot<'a> {
    /// Advertise immediately when the channel opens.
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            base: true,
            state: Rx::Free,
        }
    }
    /// Keep in reserve for a peer's explicit receive-intent request.
    pub fn reserve(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            base: false,
            state: Rx::Free,
        }
    }
    /// Total payload capacity.
    pub fn capacity(&self) -> usize {
        self.bytes.len()
    }
}
#[derive(Debug, Copy, Clone, Default)]
struct Intent {
    id: u32,
    len: u32,
    busy: bool,
}
#[derive(Debug, Clone, Copy)]
struct Fragment {
    iid: u32,
    used: usize,
    total: usize,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Grant {
    None,
    Advertise(usize),
    Ack(bool),
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Requested {
    None,
    Pending(usize),
    Accepted(usize),
    Denied,
}

/// A channel identified by name. The const bound limits remote
/// advertisements. Supply one or more receive slots by reference.
pub struct Channel<'a, const REMOTE: usize = 16> {
    pub(crate) name: Name,
    pub(crate) state: ChannelState,
    pub(crate) local: u16,
    pub(crate) remote: Option<u16>,
    opened: bool,
    acked: bool,
    confirmed: bool,
    closing: bool,
    closed: bool,
    slots: &'a mut [Slot<'a>],
    next_write: u64,
    next_read: u64,
    intents: [Intent; REMOTE],
    request: Requested,
    grant: Grant,
    pub(crate) signals: Signals,
    staging: Option<&'a mut [u8]>,
    fragment: Option<Fragment>,
}
const BAD: Error = Error::Device(Fault::Channel);
const INTENT: Error = Error::Device(Fault::Intent);
const FRAGMENT: Error = Error::Device(Fault::Fragment);
const LENGTH: Error = Error::Invalid(Invalid::Length);

impl<'a, const R: usize> Channel<'a, R> {
    /// Reserve a named channel. The client opens or accepts it explicitly.
    pub fn new(name: Name, slots: &'a mut [Slot<'a>]) -> Result<Self> {
        if R == 0
            || slots.is_empty()
            || slots.len() > u32::MAX as usize
            || slots
                .iter()
                .any(|s| s.bytes.is_empty() || s.bytes.len() > u32::MAX as usize)
        {
            return Err(Error::Invalid(Invalid::Slots));
        }
        Ok(Self {
            name,
            state: ChannelState::Closed,
            local: 0,
            remote: None,
            opened: false,
            acked: false,
            confirmed: false,
            closing: false,
            closed: false,
            slots,
            next_write: 0,
            next_read: 0,
            intents: [Intent::default(); R],
            request: Requested::None,
            grant: Grant::None,
            signals: Signals::default(),
            staging: None,
            fragment: None,
        })
    }
    /// Optional storage for messages exceeding one FIFO fragment. The
    /// remaining bytes are copied here once the first fragment is accepted.
    #[must_use]
    pub fn with_staging(mut self, b: &'a mut [u8]) -> Self {
        self.staging = Some(b);
        self
    }
    /// The handshake state.
    pub const fn state(&self) -> ChannelState {
        self.state
    }
    /// Unpadded channel name.
    pub fn name(&self) -> &[u8] {
        self.name.bytes()
    }
    /// Local and remote IDs. The remote ID need not match the local one.
    pub const fn ids(&self) -> (u16, Option<u16>) {
        (self.local, self.remote)
    }
    /// Last modem control signal state.
    pub const fn signals(&self) -> Signals {
        self.signals
    }
    /// A fragmented transmission still needs service.
    pub const fn transmitting(&self) -> bool {
        self.fragment.is_some()
    }
    /// Size of the next complete message, if any.
    pub fn pending(&self) -> Option<usize> {
        self.slots.iter().find_map(|s| match s.state {
            Rx::Ready { seq, len } if seq == self.next_read => Some(len),
            _ => None,
        })
    }
    /// Available remote buffers, excluding intents still owned by the peer.
    pub fn credits(&self) -> usize {
        self.intents
            .iter()
            .filter(|i| i.len != 0 && !i.busy)
            .count()
    }
    pub(crate) fn clear(&mut self) {
        self.state = ChannelState::Closed;
        self.remote = None;
        self.opened = false;
        self.acked = false;
        self.confirmed = false;
        self.closing = false;
        self.closed = false;
        self.next_write = 0;
        self.next_read = 0;
        self.request = Requested::None;
        self.grant = Grant::None;
        self.fragment = None;
        self.signals = Signals::default();
        self.intents.fill(Intent::default());
        for s in self.slots.iter_mut() {
            s.state = Rx::Free;
        }
    }
    fn ready(&mut self) {
        if self.state == ChannelState::Opening && self.acked && self.confirmed {
            self.state = ChannelState::Ready;
        }
    }
    pub(crate) fn request(&mut self) -> Result<()> {
        if self.state == ChannelState::Closing {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if self.state != ChannelState::Ready {
            self.state = ChannelState::Opening;
        }
        Ok(())
    }
    /// Take over what an earlier owner has opened and not closed.
    pub(crate) fn adopt(&mut self) -> Result<()> {
        if self.state != ChannelState::Closed {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.opened = true;
        self.acked = true;
        self.confirmed = true;
        self.state = ChannelState::Ready;
        Ok(())
    }
    /// Adopted, and the peer's number for it has not been seen yet.
    pub(crate) fn nameless(&self) -> bool {
        self.state == ChannelState::Ready && self.remote.is_none()
    }
    pub(crate) fn offer(&mut self, remote: u16) -> Result<()> {
        if self.remote.is_some() || self.state == ChannelState::Closing {
            return Err(BAD);
        }
        self.remote = Some(remote);
        if self.state == ChannelState::Closed {
            self.state = ChannelState::Offered;
        }
        Ok(())
    }
    pub(crate) fn ack_open(&mut self) -> Result<()> {
        if !self.opened || self.acked {
            return Err(BAD);
        }
        self.acked = true;
        self.ready();
        Ok(())
    }
    pub(crate) fn close(&mut self) -> Result<()> {
        if self.transmitting() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if self.remote.is_some() && !self.opened {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.state != ChannelState::Closed {
            if !self.opened && self.remote.is_none() {
                self.clear();
            } else {
                self.state = ChannelState::Closing;
            }
        }
        Ok(())
    }
    pub(crate) fn remote_close(&mut self) {
        self.remote = None;
        self.fragment = None;
        if self.closed || !self.opened {
            self.clear();
        } else {
            self.state = ChannelState::Closing;
        }
    }
    pub(crate) fn ack_close(&mut self) -> Result<()> {
        if !self.closing {
            return Err(BAD);
        }
        self.closed = true;
        if self.remote.is_none() {
            self.clear();
        }
        Ok(())
    }
    pub(crate) fn advertise(&mut self, m: &impl Memory, f: Frame) -> Result<()> {
        // Intents of no bytes are for zero copy, which is never agreed. The
        // peer may offer some all the same. linux: qcom_glink_native_probe
        // with GLINK_FEATURE_ZERO_COPY in 6.12
        let real = |i: &usize| f.intent(m, *i).0 != 0;
        let n = (0..f.len / 8).filter(real).count();
        if n > self.intents.iter().filter(|v| v.len == 0).count() {
            return Err(Error::Device(Fault::Capacity));
        }
        for i in (0..f.len / 8).filter(real) {
            let (len, id) = f.intent(m, i);
            if len == 0 || self.intents.iter().any(|v| v.len != 0 && v.id == id) {
                return Err(INTENT);
            }
            let dst = self.intents.iter_mut().find(|v| v.len == 0).ok_or(INTENT)?;
            *dst = Intent {
                id,
                len,
                busy: false,
            };
        }
        Ok(())
    }
    fn choose(&self, len: usize) -> Option<usize> {
        self.intents
            .iter()
            .enumerate()
            .filter(|(_, v)| !v.busy && v.len as usize >= len)
            .min_by_key(|(_, v)| v.len)
            .map(|(i, _)| i)
    }
    pub(crate) fn done(&mut self, id: u32, reuse: bool) -> Result<()> {
        if self.fragment.is_some_and(|f| f.iid == id) {
            return Err(INTENT);
        }
        let intent = self
            .intents
            .iter_mut()
            .find(|i| i.busy && i.id == id)
            .ok_or(INTENT)?;
        if reuse {
            intent.busy = false;
        } else {
            *intent = Intent::default();
        }
        Ok(())
    }
    pub(crate) fn grant(&mut self, size: u32, reuse: bool) -> Result<()> {
        if self.grant != Grant::None {
            return Err(INTENT);
        }
        if size == 0 {
            // Only of use for zero copy. Declining one is no fault.
            self.grant = Grant::Ack(false);
            return Ok(());
        }
        let enough = |s: &Slot<'_>| s.bytes.len() >= size as usize;
        self.grant = if self
            .slots
            .iter()
            .any(|s| s.state == Rx::Offered && enough(s))
        {
            Grant::Ack(true)
        } else if let Some((index, _)) = self
            .slots
            .iter()
            .enumerate()
            .filter(|(_, s)| s.state == Rx::Free && enough(s))
            .min_by_key(|(_, s)| s.bytes.len())
        {
            Grant::Advertise(index)
        } else {
            Grant::Ack(
                reuse
                    && self
                        .slots
                        .iter()
                        .any(|s| s.base && s.state != Rx::Free && enough(s)),
            )
        };
        Ok(())
    }
    pub(crate) fn grant_ack(&mut self, accepted: bool) -> Result<()> {
        let Requested::Pending(size) = self.request else {
            return Err(INTENT);
        };
        self.request = if accepted {
            Requested::Accepted(size)
        } else {
            Requested::Denied
        };
        Ok(())
    }
    /// Receive and reassemble a single fragment. Return false only when
    /// an intentless peer must wait for the application to drain a slot.
    pub(crate) fn receive(&mut self, m: &impl Memory, f: Frame, intentless: bool) -> Result<bool> {
        let start = f.header.command == Command::Data;
        let total = f.len.checked_add(f.left as usize).ok_or(FRAGMENT)?;
        let slot = if intentless {
            if start {
                if self
                    .slots
                    .iter()
                    .any(|s| matches!(s.state, Rx::Receiving { .. }))
                {
                    return Err(FRAGMENT);
                }
                if !self.slots.iter().any(|s| s.bytes.len() >= total) {
                    return Err(Error::Device(Fault::Capacity));
                }
                let Some(s) = self
                    .slots
                    .iter_mut()
                    .find(|s| s.state == Rx::Free && s.bytes.len() >= total)
                else {
                    return Ok(false);
                };
                s
            } else {
                self.slots
                    .iter_mut()
                    .find(|s| matches!(s.state, Rx::Receiving { .. }))
                    .ok_or(FRAGMENT)?
            }
        } else {
            let i = f.header.arg.checked_sub(1).ok_or(INTENT)? as usize;
            self.slots.get_mut(i).ok_or(INTENT)?
        };
        let offset = match slot.state {
            Rx::Offered if start && !intentless => 0,
            Rx::Free if start && intentless => 0,
            Rx::Receiving { got, left } if !start && left as usize == total => got,
            _ => return Err(FRAGMENT),
        };
        if offset > slot.bytes.len() || total > slot.bytes.len() - offset {
            return Err(FRAGMENT);
        }
        let got = offset + f.len;
        f.payload(m, &mut slot.bytes[offset..got]);
        if f.left != 0 {
            slot.state = Rx::Receiving { got, left: f.left };
        } else {
            slot.state = Rx::Ready {
                seq: self.next_write,
                len: got,
            };
            self.next_write = self.next_write.wrapping_add(1);
        }
        Ok(true)
    }
    pub(crate) fn recv(&mut self, bytes: &mut [u8], intentless: bool) -> Result<Option<usize>> {
        for s in self.slots.iter_mut() {
            if let Rx::Ready { seq, len } = s.state
                && seq == self.next_read
            {
                if len > bytes.len() {
                    return Err(LENGTH);
                }
                bytes[..len].copy_from_slice(&s.bytes[..len]);
                s.state = if intentless { Rx::Free } else { Rx::Release };
                self.next_read = self.next_read.wrapping_add(1);
                return Ok(Some(len));
            }
        }
        Ok(None)
    }
    /// Stage at most one datagram, committing its remote credit only after
    /// the first fragment reaches the shared FIFO.
    pub(crate) fn send(
        &mut self,
        bytes: &[u8],
        intentless: bool,
        max: usize,
        mut submit: impl FnMut(Message<'_>) -> Result<bool>,
    ) -> Result<bool> {
        if self.state != ChannelState::Ready {
            return Err(Error::Device(Fault::Closed));
        }
        if self.fragment.is_some() {
            return Ok(false);
        }
        let len = bytes.len();
        if len == 0
            || len > u32::MAX as usize
            || len > max && self.staging.as_ref().is_none_or(|s| s.len() < len - max)
        {
            return Err(LENGTH);
        }
        let selected = if intentless {
            None
        } else {
            match self.request {
                Requested::Denied => {
                    self.request = Requested::None;
                    return Err(Error::Device(Fault::Denied));
                }
                Requested::Pending(_) => return Ok(false),
                Requested::Accepted(size) if self.choose(size).is_none() => return Ok(false),
                _ => self.request = Requested::None,
            }
            if let Some(index) = self.choose(len) {
                Some(index)
            } else {
                if submit(Message::command(Header::new(
                    Command::IntentRequest,
                    self.local,
                    len as u32,
                )))? {
                    self.request = Requested::Pending(len);
                }
                return Ok(false);
            }
        };
        let iid = selected.map_or(0, |i| self.intents[i].id);
        let chunk = max.min(len);
        let left = len - chunk;
        if !submit(Message {
            header: Header::new(Command::Data, self.local, iid),
            extra: Some(wire::pair(chunk as u32, left as u32)),
            bytes: &bytes[..chunk],
        })? {
            return Ok(false);
        }
        if let Some(index) = selected {
            self.intents[index].busy = true;
        }
        if left > 0 {
            let staging = self.staging.as_mut().ok_or(LENGTH)?;
            staging[..left].copy_from_slice(&bytes[chunk..]);
            self.fragment = Some(Fragment {
                iid,
                used: 0,
                total: left,
            });
        }
        Ok(true)
    }
    /// Attempt one handshake, credit update or continuation. The original
    /// state is retained when the FIFO is full.
    pub(crate) fn service(
        &mut self,
        intentless: bool,
        reuse: bool,
        max: usize,
        mut submit: impl FnMut(Message<'_>) -> Result<bool>,
    ) -> Result<bool> {
        let cid = self.local;
        if self.state == ChannelState::Opening {
            if let Some(remote) = self.remote
                && !self.confirmed
            {
                if !submit(Message::command(Header::new(Command::OpenAck, remote, 0)))? {
                    return Ok(false);
                }
                self.confirmed = true;
                self.ready();
                return Ok(true);
            }
            if !self.opened {
                let bytes = self.name.encoded();
                if !submit(Message {
                    header: Header::new(Command::Open, cid, bytes.len() as u32),
                    extra: None,
                    bytes,
                })? {
                    return Ok(false);
                }
                self.opened = true;
                return Ok(true);
            }
        }
        if self.state == ChannelState::Closing && !self.closing && self.opened {
            if !submit(Message::command(Header::new(Command::Close, cid, 0)))? {
                return Ok(false);
            }
            self.closing = true;
            return Ok(true);
        }
        if self.state != ChannelState::Ready {
            return Ok(false);
        }
        if !intentless {
            for (index, s) in self.slots.iter_mut().enumerate() {
                if s.state == Rx::Release {
                    let keep = reuse && s.base;
                    let op = if keep {
                        Command::RxDoneReuse
                    } else {
                        Command::RxDone
                    };
                    if !submit(Message::command(Header::new(op, cid, index as u32 + 1)))? {
                        return Ok(false);
                    }
                    s.state = if keep { Rx::Offered } else { Rx::Free };
                    return Ok(true);
                }
            }
            if let Grant::Ack(yes) = self.grant {
                if !submit(Message::command(Header::new(
                    Command::IntentRequestAck,
                    cid,
                    u32::from(yes),
                )))? {
                    return Ok(false);
                }
                self.grant = Grant::None;
                return Ok(true);
            }
            let grant = if let Grant::Advertise(index) = self.grant {
                Some(index)
            } else {
                None
            };
            if let Some(index) = grant.or_else(|| {
                self.slots
                    .iter()
                    .position(|s| s.base && s.state == Rx::Free)
            }) {
                let s = &mut self.slots[index];
                if !submit(Message::intent(cid, s.bytes.len() as u32, index as u32 + 1))? {
                    return Ok(false);
                }
                s.state = Rx::Offered;
                if grant.is_some() {
                    self.grant = Grant::Ack(true);
                }
                return Ok(true);
            }
        }
        if let Some(f) = self.fragment {
            let stage = self.staging.as_ref().ok_or(FRAGMENT)?;
            let end = f.used + (f.total - f.used).min(max);
            let left = f.total - end;
            let bytes = &stage[f.used..end];
            if !submit(Message {
                header: Header::new(Command::Continuation, cid, f.iid),
                extra: Some(wire::pair(bytes.len() as u32, left as u32)),
                bytes,
            })? {
                return Ok(false);
            }
            self.fragment = if left == 0 {
                None
            } else {
                Some(Fragment { used: end, ..f })
            };
            return Ok(true);
        }
        Ok(false)
    }
}

/// Words of a channel in what is kept, next to two for each intent.
pub(crate) const WORDS: usize = 4;
const OPEN: u32 = 1 << 31;
const NAMED: u32 = 1 << 30;
const BUSY: u32 = 1 << 31;
/// Two bits for each.
pub(crate) const SLOTS: usize = 16;
const OFFERED: u32 = 1;
const OWED: u32 = 2;

impl<const R: usize> Channel<'_, R> {
    /// Between two steps of a handshake or in the middle of a message there is nothing to keep. What
    /// is kept is then from before that, and so are the frames.
    pub(crate) fn settled(&self) -> bool {
        let state = match self.state {
            ChannelState::Ready => self.remote.is_some(),
            ChannelState::Closed | ChannelState::Offered => true,
            ChannelState::Opening | ChannelState::Closing => false,
        };
        let part = |s: &Slot<'_>| matches!(s.state, Rx::Receiving { .. });
        state && self.fragment.is_none() && !self.slots.iter().any(part)
    }
    pub(crate) fn fits(&self) -> bool {
        self.slots.len() <= SLOTS && self.slots.iter().all(|s| s.bytes.len() < BUSY as usize)
    }
    pub(crate) fn word(&self, i: usize) -> u32 {
        match i {
            0 => {
                let open = if self.state == ChannelState::Ready {
                    OPEN
                } else {
                    0
                };
                open | self.remote.map_or(0, |id| NAMED | u32::from(id))
            }
            1 => match self.request {
                Requested::Pending(size) => size as u32,
                _ => 0,
            },
            2 => match self.grant {
                Grant::None => 0,
                Grant::Ack(yes) => 1 + u32::from(yes),
                Grant::Advertise(index) => 3 + index as u32,
            },
            3 => self.slots.iter().enumerate().fold(0, |all, (n, s)| {
                let state = match s.state {
                    Rx::Free => 0,
                    Rx::Offered => OFFERED,
                    Rx::Receiving { .. } | Rx::Ready { .. } | Rx::Release => OWED,
                };
                all | state << (2 * n)
            }),
            _ => {
                let intent = self.intents[(i - WORDS) / 2];
                match (i - WORDS) % 2 {
                    0 => intent.id,
                    _ => intent.len | if intent.busy { BUSY } else { 0 },
                }
            }
        }
    }
    /// The other way. A message that nobody has read is lost, and its buffer goes back.
    pub(crate) fn restore(&mut self, word: impl Fn(usize) -> u32) -> Result<()> {
        self.clear();
        let first = word(0);
        self.remote = (first & NAMED != 0).then_some(first as u16);
        if first & OPEN == 0 {
            if self.remote.is_some() {
                self.state = ChannelState::Offered;
            }
            return Ok(());
        }
        (self.opened, self.acked, self.confirmed) = (true, true, true);
        self.state = ChannelState::Ready;
        self.request = match word(1) {
            0 => Requested::None,
            size => Requested::Pending(size as usize),
        };
        self.grant = match word(2) {
            0 => Grant::None,
            n @ 1..=2 => Grant::Ack(n == 2),
            n if ((n - 3) as usize) < self.slots.len() => Grant::Advertise((n - 3) as usize),
            _ => return Err(BAD),
        };
        let slots = word(3);
        for (n, s) in self.slots.iter_mut().enumerate() {
            s.state = match slots >> (2 * n) & 3 {
                0 => Rx::Free,
                OFFERED => Rx::Offered,
                OWED => Rx::Release,
                _ => return Err(BAD),
            };
        }
        for (n, intent) in self.intents.iter_mut().enumerate() {
            let len = word(WORDS + 2 * n + 1);
            *intent = Intent {
                id: word(WORDS + 2 * n),
                len: len & !BUSY,
                busy: len & BUSY != 0,
            };
        }
        Ok(())
    }
    /// What this frame of ours has changed, after what was kept.
    pub(crate) fn sent(&mut self, m: &impl Memory, f: Frame) -> Result<()> {
        if self.state != ChannelState::Ready {
            return Err(BAD);
        }
        match f.header.command {
            Command::Data if f.left == 0 => {
                let mine = |i: &&mut Intent| i.len != 0 && i.id == f.header.arg;
                self.intents.iter_mut().find(mine).ok_or(INTENT)?.busy = true;
                self.request = Requested::None;
            }
            Command::Intent => {
                for i in 0..f.len / 8 {
                    *self.slot(f.intent(m, i).1)? = Rx::Offered;
                }
                if matches!(self.grant, Grant::Advertise(_)) {
                    self.grant = Grant::Ack(true);
                }
            }
            Command::RxDoneReuse => *self.slot(f.header.arg)? = Rx::Offered,
            Command::RxDone => *self.slot(f.header.arg)? = Rx::Free,
            Command::IntentRequest => self.request = Requested::Pending(f.header.arg as usize),
            Command::IntentRequestAck => self.grant = Grant::None,
            Command::Signals => {}
            _ => return Err(BAD),
        }
        Ok(())
    }
    fn slot(&mut self, id: u32) -> Result<&mut Rx> {
        let i = id.checked_sub(1).ok_or(INTENT)? as usize;
        self.slots.get_mut(i).map(|s| &mut s.state).ok_or(INTENT)
    }
}
