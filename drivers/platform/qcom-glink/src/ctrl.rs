//! Edge negotiation and channel dispatch. linux: qcom_glink_native_intr,
//! qcom_glink_receive_version_ack, qcom_glink_tx and qcom_glink_send.
use crate::{
    Channel, ChannelState, Error, Fault, Invalid, Name, Port, Result, Signals, Unsupported, Wait,
    channel,
    error::smem,
    fifo::{self, Frame, Message, Pipe},
    kept::{self, Kept},
    memory::{Mapping, Memory, Rpm},
    wire::{Command, Header, INTENT_REUSE, NAME_SIZE, VERSION},
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Hal, Mmio,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use qcom_ipcc::Doorbell;
use qcom_smem::{Controller as Smem, Item, Target};
const BAD: Error = Error::Invalid(Invalid::State);
const INDEX: Error = Error::Invalid(Invalid::Channel);
const UNKNOWN: Error = Error::Device(Fault::Channel);

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources validated.
    Attached,
    /// Version offered.
    Negotiating,
    /// Version agreed.
    Ready,
    /// All channels closed.
    Stopped,
    /// Malformed input or reset, discard edge.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Negotiating => Configured,
        Ready => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// GLINK control waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Peer FIFO publication, channel setup and teardown.
    pub open: Bound,
    /// Flow control and fragmented transmission.
    pub send: Bound,
}

impl Timeouts {
    /// linux: qcom_glink_create_local and qcom_glink_request_intent.
    pub const LINUX: Self = Self {
        open: Bound::new(ms(5000), us(100)),
        send: Bound::new(ms(10000), us(100)),
    };
}
/// Edge parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// AP transmit FIFO allocation in SMEM. The secure processor has its own.
    pub fifo: usize,
    /// Maximum bytes in one TX_DATA frame.
    pub fragment: usize,
    /// Offer receive intent reuse on SMEM.
    pub reuse: bool,
    /// Connection and flow control bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// linux: glink_smem_register and __qcom_glink_send.
    pub const LINUX: Self = Self {
        fifo: 16384,
        fragment: 8192,
        reuse: true,
        timeouts: Timeouts::LINUX,
    };
}
/// Result of a bounded dispatcher step. Channel numbers are local
/// slice indices, independent of protocol IDs assigned by the peer.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Event {
    /// No complete input or pending output.
    Idle,
    /// Awaiting space in an outgoing FIFO or receive slot.
    Blocked,
    /// Processed a control or data fragment.
    Progress,
    /// Peer offered a configured channel.
    Offered(usize),
    /// Peer offered a name for which the caller supplied no storage.
    Unbound(Name, u16),
    /// At least one complete message is available on this channel.
    Message(usize),
    /// The peer updated modem signals.
    Signals(usize, Signals),
    /// The peer closed its side.
    Closed(usize),
}
/// A single transport edge and its caller-owned channel table.
pub struct Controller<'a, M, const REMOTE: usize = 16> {
    bell: Doorbell<M>,
    cfg: Config,
    map: Option<Mapping>,
    state: State,
    generation: u64,
    pub(crate) channels: &'a mut [Channel<'a, REMOTE>],
    features: u32,
    reply: Option<Header>,
    blocked: bool,
    next: usize,
    /// Somebody before us had this edge. What was for them can still come.
    resumed: bool,
    kept: Option<Kept>,
}
/// Separate TX state so a channel can borrow its receive and staging
/// storage while determining which packet to send.
struct Sender<'a, M, T, H: ?Sized> {
    pipe: Pipe,
    bell: &'a Doorbell<M>,
    memory: &'a mut T,
    h: &'a H,
    blocked: &'a mut bool,
}
impl<M: Mmio, T: Memory, H: Barrier + ?Sized> Sender<'_, M, T, H> {
    #[inline]
    fn send(&mut self, msg: Message<'_>) -> Result<bool> {
        if self.pipe.send(self.memory, self.h, msg)? {
            *self.blocked = false;
            self.bell.notify(self.h);
            return Ok(true);
        }
        if !*self.blocked
            && self.pipe.send(
                self.memory,
                self.h,
                Message::command(Header::new(Command::ReadNotify, 0, 0)),
            )?
        {
            *self.blocked = true;
            self.bell.notify(self.h);
        }
        Ok(false)
    }
}
impl<'a, M: Mmio, const R: usize> Controller<'a, M, R> {
    /// Validate the named channel table and assign distinct nonzero local IDs.
    pub fn new(bell: Doorbell<M>, cfg: Config, channels: &'a mut [Channel<'a, R>]) -> Result<Self> {
        if channels.is_empty()
            || channels.len() > u16::MAX as usize
            || cfg.fifo < fifo::MIN
            || cfg.fifo > u32::MAX as usize
            || !cfg.fifo.is_multiple_of(8)
            || cfg.fragment == 0
            || cfg.timeouts.open.poll.is_zero()
            || cfg.timeouts.send.poll.is_zero()
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        for (index, ch) in channels.iter().enumerate() {
            if channels[..index].iter().any(|prior| prior.name == ch.name) {
                return Err(Error::Invalid(Invalid::Name));
            }
        }
        for (index, ch) in channels.iter_mut().enumerate() {
            ch.clear();
            ch.local = index as u16 + 1;
        }
        Ok(Self {
            bell,
            cfg,
            channels,
            map: None,
            state: State::Attached,
            generation: 0,
            features: 0,
            reply: None,
            blocked: false,
            next: 0,
            resumed: false,
            kept: None,
        })
    }
    /// Current edge state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current offer during negotiation, agreed features afterwards.
    pub const fn features(&self) -> u32 {
        self.features
    }
    /// Inspect the channel and its outstanding credits.
    pub fn channel(&self, index: usize) -> Result<&Channel<'a, R>> {
        self.channels.get(index).ok_or(INDEX)
    }
    /// Locate a configured channel by exact name.
    pub fn find(&self, name: &[u8]) -> Option<usize> {
        self.channels.iter().position(|c| c.name() == name)
    }
    /// This controller's edge generation. Zero before the first start.
    /// A new negotiation changes the generation even on the same FIFOs.
    /// Channel closes and individual service withdrawal do not change it.
    /// Discard bindings before replacing the controller itself.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    fn inactive(&self) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            Ok(())
        } else {
            Err(BAD)
        }
    }
    fn active(&self) -> Result<()> {
        if matches!(self.state, State::Ready | State::Negotiating) {
            Ok(())
        } else {
            Err(BAD)
        }
    }
    fn mapping(&self, m: &impl Memory) -> Result<Mapping> {
        self.active()?;
        let map = self.map.ok_or(BAD)?;
        map.check(m)?;
        Ok(map)
    }
    fn begin(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        m: &mut impl Memory,
        map: Mapping,
    ) -> Result<()> {
        self.generation = self.generation.checked_add(1).ok_or(BAD)?;
        self.features = if map.smem.is_some() && self.cfg.reuse {
            INTENT_REUSE
        } else {
            0
        };
        self.blocked = false;
        self.next = 0;
        self.resumed = false;
        if let Some(kept) = &mut self.kept {
            kept.clear(m);
        }
        map.reset(m);
        self.map = Some(map);
        self.reply = Some(Header::new(Command::Version, VERSION, self.features));
        enter(h, &mut self.state, State::Negotiating);
        self.flush_reply(h, m, map.tx)?;
        Ok(())
    }
    /// Set up descriptor and outgoing FIFO items and offer the protocol.
    /// The remote can allocate its own FIFO after receiving our doorbell.
    pub async fn start_smem<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        target: Target,
    ) -> Result<()> {
        self.inactive()?;
        let map = Mapping::shared(h, memory, target, self.cfg.fifo).await?;
        self.begin(h, memory.memory().map_err(smem)?, map)
    }
    /// Words of one copy of what is kept.
    const fn words(channels: usize) -> usize {
        kept::FRONT + channels * (channel::WORDS + 2 * R)
    }
    /// Bytes of the item for [`Self::keep_in`].
    pub const fn kept_size(channels: usize) -> usize {
        kept::size(Self::words(channels))
    }
    /// Keep there what both sides agree on, from now on after each frame, so that
    /// [`Self::resume_smem`] can go on with a peer that is still running. The item is only ours.
    pub fn keep_in(&mut self, item: Item) -> Result<()> {
        self.inactive()?;
        let words = Self::words(self.channels.len());
        if item.len() < kept::size(words)
            || !item.offset().is_multiple_of(4)
            || !self.channels.iter().all(Channel::fits)
        {
            return Err(Error::Invalid(Invalid::Memory));
        }
        self.kept = Some(Kept {
            at: item.offset(),
            words,
            number: 0,
        });
        Ok(())
    }
    /// Before a frame of the peer is given back, with where the next one begins, or after one of
    /// ours. If nothing can be kept now, what is kept stays right for the frames since then.
    fn save(&mut self, m: &mut impl Memory, map: Mapping, tail: Option<usize>) -> Result<()> {
        let (Some(mut kept), Some(rx)) = (self.kept, map.rx) else {
            return Ok(());
        };
        let settled = self.state == State::Ready
            && self.reply.is_none()
            && self.channels.iter().all(Channel::settled);
        if !settled {
            return Ok(());
        }
        let head = map.tx.indices(m)?.0 as u32;
        let tail = match tail {
            Some(tail) => tail,
            None => rx.indices(m)?.1,
        } as u32;
        let (features, channels) = (self.features, &*self.channels);
        kept.save(m, |i| match i {
            2 => u32::from(VERSION),
            3 => head,
            4 => tail,
            5 => features,
            _ => {
                let (i, each) = (i - kept::FRONT, channel::WORDS + 2 * R);
                channels[i / each].word(i % each)
            }
        });
        self.kept = Some(kept);
        Ok(())
    }
    /// Go on with a peer that has run all the time since an earlier controller here had this edge,
    /// with the same channels and slots. It hears nothing of that. Needs [`Self::keep_in`] first,
    /// and fails if nothing is kept: only a reset of the peer helps then.
    pub async fn resume_smem<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        target: Target,
    ) -> Result<()> {
        self.inactive()?;
        let mut map = Mapping::shared(h, memory, target, self.cfg.fifo).await?;
        if !map.discover(h, memory).await? {
            return Err(BAD);
        }
        let m = memory.memory().map_err(smem)?;
        let mut kept = self.kept.ok_or(BAD)?;
        let at = kept.newest(m).ok_or(BAD)?;
        let word = |i: usize| m.word(at + i * 4);
        let (sent, tail) = (word(3) as usize, word(4));
        if word(2) != u32::from(VERSION) {
            return Err(BAD);
        }
        for (n, c) in self.channels.iter_mut().enumerate() {
            let first = kept::FRONT + n * (channel::WORDS + 2 * R);
            c.restore(|i| word(first + i))?;
        }
        let features = word(5);
        // What went out after that.
        let (head, _, _) = map.tx.indices(m)?;
        let mut at = sent;
        while at != head {
            let used = fifo::available(map.tx.len, head, at).ok_or(Error::Device(Fault::Cursor))?;
            let frame = map.tx.frame(m, h, at, used)?;
            let frame = frame.ok_or(Error::Device(Fault::Frame))?;
            if frame.header.command != Command::ReadNotify {
                let index = self.local(frame.header.id)?;
                self.channels[index].sent(m, frame)?;
            }
            at = frame.end();
        }
        let rx = map.rx.ok_or(BAD)?;
        m.put(rx.tail, tail);
        rx.indices(m)?;
        self.kept = Some(kept);
        self.generation = self.generation.checked_add(1).ok_or(BAD)?;
        self.features = features;
        self.blocked = false;
        self.next = 0;
        self.reply = None;
        self.resumed = false;
        self.map = Some(map);
        enter(h, &mut self.state, State::Ready);
        self.save(m, map, None)
    }
    /// Before a peer starts again. It begins with an empty FIFO, and would
    /// take whatever is between that and our old write cursor for messages.
    pub async fn rewind_smem<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        target: Target,
    ) -> Result<()> {
        self.inactive()?;
        Mapping::rewind(h, memory, target).await
    }
    /// Set up both FIFOs of the secure processor, tell it where they are and
    /// offer the protocol. `location` maps [`regs::SPSS`](crate::regs::SPSS).
    /// It needs no [`Self::wait_fifo`].
    /// linux: qcom_glink_spss_register
    pub async fn start_spss<L: Mmio, B: DmaBuffer, N: Mmio>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        target: Target,
        location: &N,
    ) -> Result<()> {
        self.inactive()?;
        let map = Mapping::spss(h, memory, target).await?;
        let m = memory.memory().map_err(smem)?;
        map.place(h, m, location)?;
        self.begin(h, m, map)
    }
    /// Like [`Self::rewind_smem`] for the secure processor. It must be off:
    /// this clears its positions as well.
    pub async fn rewind_spss<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
        target: Target,
    ) -> Result<()> {
        self.inactive()?;
        Mapping::rewind_spss(h, memory, target).await
    }
    /// Probe the remote-owned FIFO. No action is needed for RPM or
    /// the secure processor.
    pub async fn discover<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<bool> {
        self.active()?;
        self.map.as_mut().ok_or(BAD)?.discover(h, memory).await
    }
    /// Bounded wait for a late SMEM FIFO.
    pub async fn wait_fifo<L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<()> {
        let mut wait = wait::Paced::start(h, Wait::Fifo, self.cfg.timeouts.open);
        loop {
            if self.discover(h, memory).await? {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Parse the RPM message RAM table and start an intentless transport.
    pub fn start_rpm<N: Mmio>(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        ram: &mut Rpm<N>,
    ) -> Result<()> {
        self.inactive()?;
        let map = Mapping::rpm(ram)?;
        self.begin(h, ram, map)
    }
    /// Go on with an RPM edge that an earlier controller has started and that
    /// was not reset since. The RPM takes no second VERSION. It never agrees
    /// to a feature, so there is nothing to ask for. The cursors stay as they
    /// are, and what waits there for the earlier owner is dropped. Channels
    /// that it had open can be taken over with [`Self::adopt`].
    pub fn resume_rpm<N: Mmio>(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        ram: &mut Rpm<N>,
    ) -> Result<()> {
        self.inactive()?;
        let map = Mapping::rpm(ram)?;
        self.generation = self.generation.checked_add(1).ok_or(BAD)?;
        self.features = 0;
        self.blocked = false;
        self.next = 0;
        self.reply = None;
        self.map = Some(map);
        self.resumed = true;
        enter(h, &mut self.state, State::Ready);
        // No more than fits there can be left over.
        for _ in 0..map.rx.map_or(0, |rx| rx.len / 8) {
            if self.pump(h, ram)? == Event::Idle {
                break;
            }
        }
        Ok(())
    }
    /// Take over a channel at the same place of the table that an earlier
    /// controller had open on this edge. Its remote ID is that of the first
    /// data that comes from an unknown channel. So exchange a message on one
    /// before the next is adopted.
    pub fn adopt(&mut self, index: usize) -> Result<()> {
        self.active()?;
        if !self.resumed || self.channels.iter().any(Channel::nameless) {
            return Err(BAD);
        }
        self.channels.get_mut(index).ok_or(INDEX)?.adopt()
    }
    /// Initiate a local open or accept a peer's offer. Service through [Self::pump].
    pub fn request(&mut self, index: usize) -> Result<()> {
        self.active()?;
        self.channels.get_mut(index).ok_or(INDEX)?.request()
    }
    /// Assign an unsolicited offer to an unused channel's buffers.
    pub fn accept(&mut self, index: usize, name: Name, remote: u16) -> Result<()> {
        self.active()?;
        if self.channel(index)?.state != ChannelState::Closed
            || self
                .channels
                .iter()
                .any(|c| c.remote == Some(remote) || c.name == name)
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let c = &mut self.channels[index];
        c.name = name;
        c.offer(remote)?;
        c.request()
    }
    /// Start a two-way close. Finish any staged transmission first.
    pub fn request_close(&mut self, index: usize) -> Result<()> {
        self.active()?;
        self.channels.get_mut(index).ok_or(INDEX)?.close()
    }
    /// Wait for both OPEN and OPEN_ACK while dispatching unrelated channels.
    pub async fn connect(
        &mut self,
        h: &(impl Hal + ?Sized),
        m: &mut impl Memory,
        index: usize,
    ) -> Result<()> {
        self.mapping(m)?;
        self.request(index)?;
        self.await_channel(h, m, index, ChannelState::Ready, Wait::Open)
            .await
    }
    /// Request closure and wait for both halves.
    pub async fn close(
        &mut self,
        h: &(impl Hal + ?Sized),
        m: &mut impl Memory,
        index: usize,
    ) -> Result<()> {
        self.mapping(m)?;
        self.request_close(index)?;
        self.await_channel(h, m, index, ChannelState::Closed, Wait::Close)
            .await
    }
    async fn await_channel(
        &mut self,
        h: &(impl Hal + ?Sized),
        m: &mut impl Memory,
        index: usize,
        goal: ChannelState,
        label: Wait,
    ) -> Result<()> {
        wait::until(h, label, self.cfg.timeouts.open, || {
            if let Err(e) = self.pump(h, m) {
                return Some(Err(e));
            }
            let state = self.channels[index].state;
            if state == goal && self.reply.is_none() {
                Some(Ok(()))
            } else if goal == ChannelState::Ready
                && matches!(state, ChannelState::Closed | ChannelState::Closing)
            {
                Some(Err(Error::Device(Fault::Closed)))
            } else {
                None
            }
        })
        .await?
    }
    fn remote(&self, id: u16) -> Result<usize> {
        self.channels
            .iter()
            .position(|c| c.remote == Some(id))
            .ok_or(UNKNOWN)
    }
    fn local(&self, id: u16) -> Result<usize> {
        let i = id.checked_sub(1).ok_or(UNKNOWN)? as usize;
        if i >= self.channels.len() {
            Err(UNKNOWN)
        } else {
            Ok(i)
        }
    }
    /// Process one complete control message. Sender-local IDs are used for
    /// data, intents and signals. OPEN_ACK and CLOSE_ACK echo our local ID.
    fn control(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &impl Memory,
        frame: Frame,
        intentless: bool,
    ) -> Result<Event> {
        let Header { command, id, arg } = frame.header;
        match command {
            Command::Version | Command::VersionAck => {
                if id != VERSION {
                    return Err(Error::Unsupported(Unsupported::Version(id)));
                }
                if self.state == State::Ready && command == Command::Version {
                    return Err(Error::Device(Fault::Reset));
                }
                let previous = self.features;
                self.features &= arg;
                if command == Command::Version {
                    self.reply = Some(Header::new(Command::VersionAck, VERSION, self.features));
                } else if arg != previous {
                    self.reply = Some(Header::new(Command::Version, VERSION, self.features));
                } else if self.state != State::Ready {
                    enter(h, &mut self.state, State::Ready);
                }
            }
            Command::Open => {
                let mut bytes = [0; NAME_SIZE];
                frame.payload(m, &mut bytes[..frame.len]);
                let name = Name::decode(&bytes[..frame.len])?;
                if self.remote(id).is_ok() {
                    return Err(UNKNOWN);
                }
                let Some(index) = self.find(name.bytes()) else {
                    return Ok(Event::Unbound(name, id));
                };
                self.channels[index].offer(id)?;
                return Ok(Event::Offered(index));
            }
            Command::OpenAck => {
                let index = self.local(id)?;
                self.channels[index].ack_open()?;
            }
            Command::Close => {
                self.reply = Some(Header::new(Command::CloseAck, id, 0));
                if let Ok(index) = self.remote(id) {
                    self.channels[index].remote_close();
                    return Ok(Event::Closed(index));
                }
            }
            Command::CloseAck => {
                let index = self.local(id)?;
                self.channels[index].ack_close()?;
            }
            Command::ReadNotify => (),
            Command::Signals => {
                let index = self.remote(id)?;
                self.channels[index].signals = Signals(arg);
                return Ok(Event::Signals(index, Signals(arg)));
            }
            Command::Data | Command::Continuation => {
                let index = match self.remote(id) {
                    Err(_) if self.resumed => {
                        let new = self.channels.iter().position(Channel::nameless);
                        let Some(index) = new.filter(|_| command == Command::Data) else {
                            return Ok(Event::Progress);
                        };
                        self.channels[index].remote = Some(id);
                        index
                    }
                    known => known?,
                };
                let channel = &mut self.channels[index];
                if channel.state == ChannelState::Closing {
                    return Ok(Event::Progress);
                }
                if channel.state != ChannelState::Ready {
                    return Err(UNKNOWN);
                }
                if !channel.receive(m, frame, intentless)? {
                    return Ok(Event::Blocked);
                }
                if frame.left == 0 {
                    return Ok(Event::Message(index));
                }
            }
            other => {
                if intentless {
                    return Err(Error::Unsupported(Unsupported::Mode));
                }
                let index = self.remote(id)?;
                let c = &mut self.channels[index];
                if c.state == ChannelState::Closing {
                    return Ok(Event::Progress);
                }
                let reuse = self.features & INTENT_REUSE != 0;
                match other {
                    Command::Intent => c.advertise(m, frame)?,
                    Command::RxDone => c.done(arg, false)?,
                    Command::RxDoneReuse if reuse => c.done(arg, true)?,
                    Command::IntentRequest => c.grant(arg, reuse)?,
                    Command::IntentRequestAck if arg < 2 => c.grant_ack(arg != 0)?,
                    _ => return Err(Error::Device(Fault::Frame)),
                }
            }
        }
        Ok(Event::Progress)
    }
    fn flush_reply(
        &mut self,
        h: &(impl Barrier + ?Sized),
        m: &mut impl Memory,
        pipe: Pipe,
    ) -> Result<bool> {
        if let Some(reply) = self.reply {
            let mut sender = Sender {
                pipe,
                bell: &self.bell,
                memory: m,
                h,
                blocked: &mut self.blocked,
            };
            if !sender.send(Message::command(reply))? {
                return Ok(false);
            }
            self.reply = None;
        }
        Ok(true)
    }
    fn maximum(&self, pipe: Pipe) -> usize {
        self.cfg.fragment.min(pipe.len - fifo::RESERVE - 16)
    }
    pub(crate) fn service(
        &mut self,
        h: &(impl Barrier + ?Sized),
        m: &mut impl Memory,
    ) -> Result<Event> {
        let map = self.mapping(m)?;
        if self.reply.is_some() {
            return Ok(if self.flush_reply(h, m, map.tx)? {
                Event::Progress
            } else {
                Event::Blocked
            });
        }
        if self.state != State::Ready {
            return Ok(Event::Idle);
        }
        let max = self.maximum(map.tx);
        let mut sender = Sender {
            pipe: map.tx,
            bell: &self.bell,
            memory: m,
            h,
            blocked: &mut self.blocked,
        };
        for _ in 0..self.channels.len() {
            let index = self.next;
            self.next = if index + 1 == self.channels.len() {
                0
            } else {
                index + 1
            };
            if self.channels[index].service(
                map.smem.is_none(),
                self.features & INTENT_REUSE != 0,
                max,
                |msg| sender.send(msg),
            )? {
                return Ok(Event::Progress);
            }
        }
        Ok(if self.blocked {
            Event::Blocked
        } else {
            Event::Idle
        })
    }
    fn step(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        m: &mut impl Memory,
        map: Mapping,
    ) -> Result<Event> {
        if !self.flush_reply(h, m, map.tx)? {
            return Ok(Event::Blocked);
        }
        let mut event = Event::Idle;
        if let Some(rx) = map.rx
            && let Some(frame) = rx.next(m, h)?
        {
            let result = self.control(h, m, frame, map.smem.is_none());
            if map.smem.is_none() && m.word(rx.tail + 4) == u32::MAX {
                return Err(Error::Gone);
            }
            event = result?;
            if event != Event::Blocked {
                self.save(m, map, Some(frame.end()))?;
                frame.consume(m, h);
                if frame.header.command == Command::ReadNotify {
                    self.bell.notify(h);
                }
            }
        }
        let output = self.service(h, m)?;
        if output == Event::Progress {
            self.save(m, map, None)?;
        }
        if event == Event::Idle {
            Ok(output)
        } else {
            Ok(event)
        }
    }
    /// Dispatch at most one incoming frame and advance outgoing control or
    /// fragmentation work. An invalid frame poisons the edge until reset.
    #[inline]
    pub fn pump(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        m: &mut impl Memory,
    ) -> Result<Event> {
        let map = self.mapping(m)?;
        let r = self.step(h, m, map);
        // RPM frames span multiple MMIO reads. If the aperture vanishes
        // between the two header words, the length or opcode alone
        // looks malformed. A cursor cannot legitimately be all ones.
        let lost_ram = r.is_err() && map.smem.is_none() && m.word(map.tx.tail + 4) == u32::MAX;
        let r = if lost_ram || matches!(r, Ok(Event::Idle | Event::Blocked)) && !self.bell.present()
        {
            Err(Error::Gone)
        } else {
            r
        };
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Update native modem signals. False means no FIFO space.
    pub fn signals(
        &mut self,
        h: &(impl Barrier + ?Sized),
        m: &mut impl Memory,
        index: usize,
        bits: Signals,
    ) -> Result<bool> {
        let map = self.mapping(m)?;
        let ch = self.channel(index)?;
        if ch.state != ChannelState::Ready {
            return Err(BAD);
        }
        let msg = Header::new(Command::Signals, ch.local, bits.0);
        let mut sender = Sender {
            pipe: map.tx,
            bell: &self.bell,
            memory: m,
            h,
            blocked: &mut self.blocked,
        };
        sender.send(Message::command(msg))
    }
    pub(crate) fn send(
        &mut self,
        h: &(impl Barrier + ?Sized),
        m: &mut impl Memory,
        index: usize,
        bytes: &[u8],
    ) -> Result<bool> {
        let map = self.mapping(m)?;
        let max = self.maximum(map.tx);
        let mut sender = Sender {
            pipe: map.tx,
            bell: &self.bell,
            memory: m,
            h,
            blocked: &mut self.blocked,
        };
        let sent =
            self.channels[index].send(bytes, map.smem.is_none(), max, |msg| sender.send(msg));
        // It may have asked for a buffer instead.
        if sent.is_ok() {
            self.save(m, map, None)?;
        }
        sent
    }
    pub(crate) fn recv(
        &mut self,
        m: &impl Memory,
        index: usize,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        let map = self.mapping(m)?;
        let c = &mut self.channels[index];
        if c.state != ChannelState::Ready {
            return Err(Error::Device(Fault::Closed));
        }
        c.recv(dst, map.smem.is_none())
    }
    /// Borrow an already opened channel as an [ipc::Packet] transport.
    pub fn port<'s, T: Memory, H: Barrier + Diag + ?Sized>(
        &'s mut self,
        h: &'s H,
        m: &'s mut T,
        index: usize,
    ) -> Result<Port<'s, 'a, M, T, H, R>> {
        self.mapping(m)?;
        if self.channel(index)?.state != ChannelState::Ready {
            return Err(BAD);
        }
        Ok(Port {
            ctrl: self,
            h,
            m,
            index,
        })
    }
    /// Wait for all fragments of the locally queued message to reach the
    /// FIFO. A remote RX_DONE can arrive later.
    pub async fn flush(
        &mut self,
        h: &(impl Hal + ?Sized),
        m: &mut impl Memory,
        index: usize,
    ) -> Result<()> {
        self.channel(index)?;
        wait::until(h, Wait::Send, self.cfg.timeouts.send, || {
            if let Err(e) = self.pump(h, m) {
                return Some(Err(e));
            }
            if self.channels[index].state != ChannelState::Ready {
                return Some(Err(Error::Device(Fault::Closed)));
            }
            (!self.channels[index].transmitting()).then_some(Ok(()))
        })
        .await?
    }
    /// Stop only once all client channels have completed close.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.active()?;
        if self.reply.is_some()
            || self
                .channels
                .iter()
                .any(|c| !matches!(c.state, ChannelState::Closed | ChannelState::Offered))
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.drop_edge();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn drop_edge(&mut self) {
        for c in self.channels.iter_mut() {
            c.clear();
        }
        self.map = None;
        self.reply = None;
        self.features = 0;
        self.blocked = false;
        self.resumed = false;
    }
    /// Forget both halves after a confirmed peer reset. The next startup
    /// publishes fresh local cursors and rediscovers the remote FIFO. Call
    /// [`Self::rewind_smem`] before the peer runs again.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.drop_edge();
        enter(h, &mut self.state, State::Attached);
    }
}
