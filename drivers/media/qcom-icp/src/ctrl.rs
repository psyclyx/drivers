//! Handshake, sessions, frames and power collapse. Linux `hfi.c`,
//! `cam_icp_hw_mgr.c` and `cam_icp_v2_core.c`.
use crate::{
    Class, Core, Error, Fault, Invalid, Op, Property, Region, Result, Status, Wait, queue,
    queue::{Queue, Shared, is_corrupt},
    regs as r,
    wire::{MESSAGE_WORDS, Message, Packet},
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Nothing shared with the firmware.
    Attached,
    /// Handshake and initialization.
    Starting,
    /// Takes commands.
    Ready,
    /// Waiting for permission to collapse.
    Suspending,
    /// Quiet. The secure world may suspend the processor.
    Suspended,
    /// Handshake after a power collapse.
    Resuming,
    /// Needs a restart of the firmware and [`Controller::halted`].
    Failed,
    /// Removed.
    Gone,
}
hw::staged! {
    State{Attached=>Attached,Starting=>Reset,Ready=>Running,Suspending=>Running,Suspended=>Stopped,Resuming=>Reset,Failed=>Failed,Gone=>Failed,}
}

/// Wait policy.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Register handshake.
    pub handshake: Bound,
    /// Initialization message.
    pub init: Bound,
    /// Open, configure, map and unmap.
    pub session: Bound,
    /// Abort.
    pub abort: Bound,
    /// Close.
    pub close: Bound,
    /// Permission to collapse.
    pub collapse: Bound,
}
impl Timeouts {
    /// `HFI_POLL_TIMEOUT_US` and the completion timeouts of
    /// `cam_icp_hw_mgr.c`. Linux waits for interrupts where this driver
    /// polls every half millisecond.
    pub const LINUX: Self = {
        let answer = Bound::new(ms(5000), us(500));
        Self {
            handshake: Bound::new(ms(1500), us(10)),
            init: answer,
            session: answer,
            abort: Bound::new(ms(2000), us(500)),
            close: Bound::new(ms(1000), us(500)),
            collapse: answer,
        }
    };
    fn valid(&self) -> bool {
        [
            self.handshake,
            self.init,
            self.session,
            self.abort,
            self.close,
            self.collapse,
        ]
        .iter()
        .all(|b| b.limit.is_zero() || !b.poll.is_zero())
    }
    const fn of(&self, op: Op) -> Bound {
        match op {
            Op::Abort => self.abort,
            Op::Close => self.close,
            _ => self.session,
        }
    }
}

/// Address ranges that the firmware maps for itself. The IOMMU domain is
/// the caller's.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Windows {
    /// Command and frame buffers.
    pub shared: Region,
    /// Image buffers, below and above a hole. The sizes are the low words
    /// of 64-bit sizes, as in Linux.
    pub io: [Region; 2],
    /// Trace buffer.
    pub trace: Region,
    /// Uncached memory that contains the shared memory of this driver, but
    /// not the global signaling memory in front of it.
    pub uncached: Region,
    /// Device registers for [`MemoryRegion`](crate::MemoryRegion).
    pub device: Region,
}
impl Windows {
    /// `msm_cam_smmu_icp` of the OnePlus 15 for the ICP of a pipeline.
    /// The shared memory of this driver goes to the start of `uncached`.
    #[must_use]
    pub const fn oneplus_15(core: Core) -> Self {
        let (shared, uncached) = match core {
            Core::Ipe => (0x80e0_0000, 0x8060_0000),
            Core::Ofe => (0xb920_0000, 0x80b0_0000),
        };
        Self {
            shared: Region::new(shared, 0x3840_0000),
            io: [Region::new(0xf160_0000, 0x0ea0_0000), Region::new(0, 0)],
            trace: Region::new(0x8000_0000, 0x10_0000),
            uncached: Region::new(uncached, 0x30_0000),
            device: Region::new(0x8010_0000, 0x30_0000),
        }
    }
}

/// Names one session across its life. Never reused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SessionId {
    slot: u32,
    generation: u32,
}
impl SessionId {
    /// The word pair that the firmware echoes.
    pub(crate) const fn token(self) -> u64 {
        (self.generation as u64) << 32 | (self.slot as u64 + 1)
    }
}
#[derive(Debug, Clone, Copy)]
struct Session {
    id: SessionId,
    handle: u32,
    pending: Option<Op>,
    configured: bool,
}
/// A buffer that the firmware may read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flight<P> {
    /// Its session.
    pub session: SessionId,
    /// Frame number. `None` is an IO configuration.
    pub request: Option<u64>,
    /// The buffer.
    pub payload: P,
}
/// What the firmware reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<P> {
    /// A session command without a buffer finished. A failed
    /// [`Op::Open`] and a finished [`Op::Close`] end the session.
    Done {
        /// The session.
        session: SessionId,
        /// The command.
        op: Op,
        /// Its result.
        status: Status,
    },
    /// The firmware is done with a buffer.
    Returned {
        /// The buffer, owned by the CPU again.
        flight: Flight<P>,
        /// Its result.
        status: Status,
        /// Scratch bytes for a configuration, scratch address for a frame.
        scratch: u32,
    },
    /// Answer to [`Controller::ping`].
    Pong(u64),
    /// A firmware event other than a system error.
    Notice {
        /// Firmware handle or zero.
        handle: u32,
        /// `HFI_EVENT_*`.
        event: u32,
        /// Its data words.
        data: [u32; 2],
    },
    /// A message that belongs to nothing, by type.
    Stray(u32),
}
impl<P> Event<P> {
    fn answers(&self, id: SessionId, op: Op) -> Option<Status> {
        match self {
            Self::Done {
                session,
                op: o,
                status,
            } if *session == id && *o == op => Some(*status),
            Self::Returned { flight, status, .. }
                if flight.session == id && flight.request.is_none() && op == Op::Configure =>
            {
                Some(*status)
            }
            _ => None,
        }
    }
}
/// Header of a log message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Log {
    /// Message type.
    pub kind: u32,
    /// Raw 64-bit time stamp.
    pub stamp: u64,
    /// Text bytes in the message. The part past the caller's slice is lost.
    pub len: usize,
}

/// Acknowledged interrupt status.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u32);
/// Mappings for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    csr: M,
    watchdog: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Sample and acknowledge, `cam_icp_v2_handle_irq()`.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.csr, &self.watchdog)
    }
}
#[inline]
fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn take(csr: &impl Mmio, watchdog: &impl Mmio) -> Result<Irq> {
    let status = read(csr, r::IRQ_STATUS)?;
    if status != 0 {
        csr.write(r::IRQ_CLEAR, status);
        csr.write(r::IRQ_COMMAND, 2);
        if status & r::BITE != 0 {
            watchdog.write(r::WD_CONTROL, 0);
            watchdog.write(r::WD_CLEAR, 1);
        }
    }
    Ok(Irq(status))
}

/// One ICP with up to `S` sessions and `F` buffers in flight.
///
/// `D` is the shared memory of [`queue::SIZE`] bytes, `P` a buffer handed
/// to the firmware.
pub struct Controller<M, D, P, const S: usize, const F: usize> {
    csr: M,
    watchdog: M,
    shared: Shared<D>,
    core: Core,
    windows: Windows,
    timeouts: Timeouts,
    state: State,
    firmware: Option<u32>,
    sessions: [Option<Session>; S],
    flights: [Option<Flight<P>>; F],
    generation: u32,
    /// Answer to the system command that the controller waits for.
    answer: Option<Status>,
}
impl<M: Mmio, D: DmaBuffer, P: DmaBuffer, const S: usize, const F: usize>
    Controller<M, D, P, S, F>
{
    /// Attach the `icp_csr` and `icp_wd0` windows. Touches nothing.
    pub fn new(
        csr: M,
        watchdog: M,
        shared: D,
        core: Core,
        windows: Windows,
        timeouts: Timeouts,
    ) -> Result<Self> {
        if !timeouts.valid() {
            return Err(Invalid::Interval.into());
        }
        Ok(Self {
            csr,
            watchdog,
            shared: Shared::new(shared)?,
            core,
            windows,
            timeouts,
            state: State::Attached,
            firmware: None,
            sessions: [None; S],
            flights: core::array::from_fn(|_| None),
            generation: 0,
            answer: None,
        })
    }
    /// Lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Raw firmware version after [`Self::start`].
    #[must_use]
    pub const fn firmware(&self) -> Option<u32> {
        self.firmware
    }
    /// Buffers that the controller holds.
    #[must_use]
    pub fn in_flight(&self) -> usize {
        self.flights.iter().flatten().count()
    }
    /// Interrupt side.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            csr: self.csr.clone(),
            watchdog: self.watchdog.clone(),
        }
    }
    /// Take everything out. The firmware must be stopped or cut off its
    /// memory.
    pub fn into_buffers(self) -> (D, [Option<Flight<P>>; F]) {
        (self.shared.into_inner(), self.flights)
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let to = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, to);
        e
    }
    fn expect(&self, states: &[State]) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            s if states.contains(&s) => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }

    /// Hand the memory map over and wait for the answer, the common part
    /// of `cam_hfi_init()` and `cam_hfi_resume()`.
    async fn handshake<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let general = |n: usize| r::GENERAL.at(n, 4);
        let w = &self.windows;
        let one = |n: usize, v: u32| self.csr.write(general(n), v);
        let two = |n: usize, v: Region| {
            one(n, v.addr);
            one(n + 1, v.len);
        };
        read(&self.csr, r::IRQ_STATUS)?;
        one(r::TABLE, self.shared.address(queue::TABLE));
        one(r::REASON, self.shared.address(queue::REASON));
        two(r::SHARED, w.shared);
        two(
            r::HEAP,
            Region::new(self.shared.address(0), queue::HEAP as u32),
        );
        two(r::TRACE, w.trace);
        two(r::IO, w.io[0]);
        two(r::IO + 2, w.io[1]);
        two(r::UNCACHED, w.uncached);
        two(r::DEVICE, w.device);
        one(r::REQUEST, 1);
        let response = general(r::RESPONSE);
        wait::until(h, Wait::Handshake, self.timeouts.handshake, || {
            match read(&self.csr, response) {
                Ok(0) => None,
                Ok(1) => Some(Ok(())),
                Ok(v) => Some(Err(Fault::Handshake(v).into())),
                Err(e) => Some(Err(e)),
            }
        })
        .await??;
        self.firmware = Some(read(&self.csr, general(r::FIRMWARE))?);
        self.csr.write(r::IRQ_MASK, r::BITE | r::MESSAGE);
        Ok(())
    }
    /// Initialize the interface with firmware that the secure world has
    /// just started. Dropped or failed, it needs a restart of the firmware
    /// and [`Self::halted`] first. Follow it with [`Property::Memory`].
    pub async fn start<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.expect(&[State::Attached])?;
        enter(h, &mut self.state, State::Starting);
        self.shared.format(h);
        self.boot(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    async fn boot<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.handshake(h).await?;
        self.answer = None;
        self.send(h, &Packet::init())?;
        let bound = self.timeouts.init;
        let status = self.answered(h, Wait::Init, bound, &mut |_| {}).await?;
        if !status.is_ok() {
            return Err(Fault::Init(status.0).into());
        }
        Ok(())
    }
    /// Pump messages until the pending system command is answered.
    async fn answered<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        site: Wait,
        bound: Bound,
        sink: &mut impl FnMut(Event<P>),
    ) -> Result<Status> {
        wait::until(h, site, bound, || {
            loop {
                match self.service(h) {
                    Ok(Some(event)) => sink(event),
                    Ok(None) => return self.answer.take().map(Ok),
                    Err(e) => return Some(Err(e)),
                }
            }
        })
        .await?
    }
    fn send<B: Barrier + ?Sized>(&mut self, b: &B, packet: &Packet) -> Result<()> {
        self.shared.push(b, packet.words())?;
        self.csr.write(r::DOORBELL, 1);
        Ok(())
    }
    /// Send in state [`State::Ready`]. A full queue changes nothing.
    fn command<H: Diag + Barrier + ?Sized>(&mut self, h: &H, packet: &Packet) -> Result<()> {
        self.expect(&[State::Ready])?;
        self.send(h, packet)
            .map_err(|e| if is_corrupt(&e) { self.fail(h, e) } else { e })
    }
    /// Set a property. The firmware does not answer.
    pub fn configure<H: Diag + Barrier + ?Sized>(&mut self, h: &H, p: Property<'_>) -> Result<()> {
        let packet = Packet::property(self.core, p)?;
        self.command(h, &packet)
    }
    /// Ask for an [`Event::Pong`].
    pub fn ping<H: Diag + Barrier + ?Sized>(&mut self, h: &H, token: u64) -> Result<()> {
        self.command(h, &Packet::ping(token))
    }

    fn idle(&self, id: SessionId) -> Result<Session> {
        self.expect(&[State::Ready])?;
        match self.sessions.get(id.slot as usize) {
            Some(Some(s)) if s.id == id && s.pending.is_none() => Ok(*s),
            _ => Err(Invalid::Session.into()),
        }
    }
    fn pend(&mut self, id: SessionId, op: Option<Op>) {
        if let Some(Some(s)) = self.sessions.get_mut(id.slot as usize)
            && s.id == id
        {
            s.pending = op;
        }
    }
    fn live(&self, id: SessionId) -> bool {
        matches!(self.sessions.get(id.slot as usize), Some(Some(s)) if s.id == id)
    }
    /// Create a session. Wait for it with [`Self::settle`], then
    /// [`Self::set_io`].
    pub fn open<H: Diag + Barrier + ?Sized>(&mut self, h: &H, class: Class) -> Result<SessionId> {
        self.expect(&[State::Ready])?;
        let Some(slot) = self.sessions.iter().position(Option::is_none) else {
            return Err(Invalid::Slots.into());
        };
        let id = SessionId {
            slot: slot as u32,
            generation: self.generation,
        };
        self.command(h, &Packet::open(self.core, class, id.token()))?;
        self.generation = self.generation.wrapping_add(1);
        self.sessions[slot] = Some(Session {
            id,
            handle: 0,
            pending: Some(Op::Open),
            configured: false,
        });
        Ok(id)
    }
    /// Pass a buffer. Nothing keeps it on an error.
    fn hand_over<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        flight: Flight<P>,
    ) -> core::result::Result<(), (Error, P)> {
        let check = || {
            let session = self.idle(flight.session)?;
            let of_session = |f: &&Flight<P>| f.session == flight.session;
            let mut busy = self.flights.iter().flatten().filter(of_session);
            match flight.request {
                None if busy.next().is_some() => return Err(Invalid::Busy.into()),
                Some(_) if !session.configured => return Err(Invalid::Session.into()),
                Some(n) if busy.any(|f| f.request == Some(n)) => {
                    return Err(Invalid::Request(n).into());
                }
                _ => {}
            }
            let (start, len) = (flight.payload.bus_addr().0, flight.payload.len() as u64);
            if start == 0 || len == 0 || start.checked_add(len).is_none_or(|end| end > 1 << 32) {
                return Err(Invalid::Buffer.into());
            }
            let slot = self.flights.iter().position(Option::is_none);
            let slot = slot.ok_or(Error::Invalid(Invalid::Slots))?;
            Ok((session.handle, slot, start as u32))
        };
        let (handle, slot, addr) = match check() {
            Ok(v) => v,
            Err(e) => return Err((e, flight.payload)),
        };
        let op = match flight.request {
            Some(_) => Op::Frame,
            None => Op::Configure,
        };
        let tokens = [flight.session.token(), flight.request.unwrap_or(0)];
        flight.payload.sync_for_device(0, flight.payload.len());
        if let Err(e) = self.command(h, &Packet::buffer(self.core, op, tokens, handle, addr)) {
            return Err((e, flight.payload));
        }
        if flight.request.is_none() {
            self.pend(flight.session, Some(Op::Configure));
        }
        self.flights[slot] = Some(flight);
        Ok(())
    }
    /// Pass the IO configuration of a session, once and before its frames.
    pub fn set_io<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        session: SessionId,
        payload: P,
    ) -> core::result::Result<(), (Error, P)> {
        self.hand_over(
            h,
            Flight {
                session,
                request: None,
                payload,
            },
        )
    }
    /// Queue a frame. `payload` is the frame command that user space
    /// prepared. Its image buffers must live as long: wrap them into `P`.
    #[inline]
    pub fn submit<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        session: SessionId,
        request: u64,
        payload: P,
    ) -> core::result::Result<(), (Error, P)> {
        self.hand_over(
            h,
            Flight {
                session,
                request: Some(request),
                payload,
            },
        )
    }
    fn control<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        id: SessionId,
        op: Op,
        packet: impl FnOnce(Core, u64, u32) -> Result<Packet>,
    ) -> Result<()> {
        let session = self.idle(id)?;
        self.command(h, &packet(self.core, id.token(), session.handle)?)?;
        self.pend(id, Some(op));
        Ok(())
    }
    /// Map command memory ahead of its use, or unmap it. Linux skips this
    /// for the OFE, and so does an error here.
    pub fn map<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        id: SessionId,
        on: bool,
        regions: &[Region],
    ) -> Result<()> {
        if self.core == Core::Ofe {
            return Err(Invalid::Regions.into());
        }
        let op = if on { Op::Map } else { Op::Unmap };
        self.control(h, id, op, |core, token, handle| {
            Packet::map(core, on, token, handle, regions)
        })
    }
    /// Drop the frames of a session. They come back as
    /// [`Status::ABORTED`].
    pub fn abort<H: Diag + Barrier + ?Sized>(&mut self, h: &H, id: SessionId) -> Result<()> {
        self.control(h, id, Op::Abort, |core, token, handle| {
            Ok(Packet::abort(core, token, handle))
        })
    }
    /// Destroy a session. Abort its frames before. Once closed,
    /// [`Self::reclaim`] returns what the firmware did not.
    pub fn close<H: Diag + Barrier + ?Sized>(&mut self, h: &H, id: SessionId) -> Result<()> {
        self.control(h, id, Op::Close, |core, token, handle| {
            Ok(Packet::close(core, token, handle))
        })
    }
    /// Next buffer of an ended session or of firmware that was stopped.
    pub fn reclaim(&mut self) -> Option<Flight<P>> {
        let i = (0..F).find(|i| matches!(&self.flights[*i], Some(f) if !self.live(f.session)))?;
        self.flights[i].take()
    }
    /// Pump messages until the pending command of a session is answered.
    /// Every event goes to `sink`, the answer included. After a timeout
    /// the command stays pending.
    pub async fn settle<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        id: SessionId,
        mut sink: impl FnMut(Event<P>),
    ) -> Result<Status> {
        self.expect(&[State::Ready])?;
        let pending = self.sessions.get(id.slot as usize).copied().flatten();
        let Some(op) = pending.filter(|s| s.id == id).and_then(|s| s.pending) else {
            return Err(Invalid::Session.into());
        };
        wait::until(h, Wait::Session, self.timeouts.of(op), || {
            loop {
                match self.service(h) {
                    Ok(Some(event)) => {
                        let answer = event.answers(id, op);
                        sink(event);
                        if let Some(status) = answer {
                            return Some(Ok(status));
                        }
                    }
                    Ok(None) => return None,
                    Err(e) => return Some(Err(e)),
                }
            }
        })
        .await?
    }

    /// Account for an acknowledged status. Returns whether to drain
    /// [`Self::poll`].
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<bool> {
        if matches!(self.state, State::Gone | State::Failed) {
            return self.expect(&[]).map(|()| false);
        }
        if irq.0 & r::BITE != 0 {
            return Err(self.fail(h, Fault::Watchdog.into()));
        }
        Ok(irq.0 & r::MESSAGE != 0)
    }
    /// [`Self::on_irq`] and [`Self::poll`] without an interrupt handler.
    #[inline]
    pub fn service<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Option<Event<P>>> {
        self.active()?;
        let irq = take(&self.csr, &self.watchdog).map_err(|e| self.fail(h, e))?;
        self.on_irq(h, irq)?;
        self.poll(h)
    }
    fn active(&self) -> Result<()> {
        self.expect(&[State::Starting, State::Ready, State::Suspending])
    }
    /// Next event. Call it until `None` after each message interrupt.
    #[inline]
    pub fn poll<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Option<Event<P>>> {
        self.active()?;
        loop {
            let mut words = [0; MESSAGE_WORDS];
            let len = self
                .shared
                .pop(h, Queue::Message, &mut words, (0, &mut []))
                .map_err(|e| self.fail(h, e))?;
            let Some(len) = len else { return Ok(None) };
            let known = &words[..len.min(MESSAGE_WORDS)];
            let message = Message::parse(self.core, known)
                .ok_or_else(|| self.fail(h, Fault::Message(words[1]).into()))?;
            if let Some(event) = self.dispatch(h, message, words[1])? {
                return Ok(Some(event));
            }
        }
    }
    fn dispatch<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        message: Message,
        kind: u32,
    ) -> Result<Option<Event<P>>> {
        let stray = Event::Stray(kind);
        Ok(Some(match message {
            Message::Initialized(status) => {
                self.answer = Some(status);
                return Ok(None);
            }
            Message::CollapseReady => {
                self.answer = Some(Status::SUCCESS);
                return Ok(None);
            }
            Message::Pong(token) => Event::Pong(token),
            Message::Event { event: 1, data, .. } => {
                return Err(self.fail(h, Fault::System(data[0]).into()));
            }
            Message::Event {
                handle,
                event,
                data,
            } => Event::Notice {
                handle,
                event,
                data,
            },
            Message::Other(_) => stray,
            Message::Opened {
                token,
                status,
                handle,
            } => {
                let Some(slot) = self.waiting(token, Op::Open) else {
                    return Ok(Some(stray));
                };
                // linux: cam_icp_mgr_create_handle() checks the handle only.
                let status = if handle == 0 && status.is_ok() {
                    Status(1)
                } else {
                    status
                };
                self.finish(slot, Op::Open, status, handle).unwrap_or(stray)
            }
            Message::Done {
                op: op @ (Op::Configure | Op::Frame),
                tokens,
                status,
                scratch,
            } => {
                let request = (op == Op::Frame).then_some(tokens[1]);
                let Some(flight) = self.land(h, tokens[0], request) else {
                    return Ok(Some(stray));
                };
                if op == Op::Configure
                    && let Some(slot) = self.waiting(tokens[0], op)
                {
                    self.finish(slot, op, status, 0);
                }
                Event::Returned {
                    flight,
                    status,
                    scratch,
                }
            }
            Message::Done {
                op, tokens, status, ..
            } => match self.waiting(tokens[0], op) {
                Some(slot) => self.finish(slot, op, status, 0).unwrap_or(stray),
                None => stray,
            },
        }))
    }
    /// The slot whose session waits for `op`.
    fn waiting(&self, token: u64, op: Op) -> Option<usize> {
        self.sessions
            .iter()
            .position(|s| matches!(s, Some(s) if s.id.token() == token && s.pending == Some(op)))
    }
    fn finish(&mut self, slot: usize, op: Op, status: Status, handle: u32) -> Option<Event<P>> {
        let entry = &mut self.sessions[slot];
        let s = entry.as_mut()?;
        let session = s.id;
        s.pending = None;
        match op {
            Op::Open if status.is_ok() => s.handle = handle,
            Op::Open => *entry = None,
            Op::Close if status.is_ok() => *entry = None,
            Op::Configure => s.configured = status.is_ok(),
            _ => {}
        }
        Some(Event::Done {
            session,
            op,
            status,
        })
    }
    /// Take a buffer back.
    fn land<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        token: u64,
        request: Option<u64>,
    ) -> Option<Flight<P>> {
        let flight = self
            .flights
            .iter_mut()
            .find(|f| matches!(f, Some(f) if f.session.token() == token && f.request == request))?
            .take()?;
        b.fence(Fence::DmaRead);
        flight.payload.sync_for_cpu(0, flight.payload.len());
        Some(flight)
    }

    /// Next log message, its text copied to `text`. `None` when the log is
    /// empty. Linux drains it after every interrupt.
    pub fn log<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        text: &mut [u8],
    ) -> Result<Option<Log>> {
        self.active()?;
        let mut head = [0; 6];
        let popped = self.shared.pop(h, Queue::Log, &mut head, (6, text));
        let Some(words) = popped.map_err(|e| self.fail(h, e))? else {
            return Ok(None);
        };
        let [_, kind, message, size, high, low] = head;
        if kind != 0x2_0003 || words < 6 {
            return Err(self.fail(h, Fault::Message(kind).into()));
        }
        Ok(Some(Log {
            kind: message,
            stamp: u64::from(high) << 32 | u64::from(low),
            len: (size as usize).min(4 * (words - 6)),
        }))
    }
    /// Copy the text that the firmware leaves after a failure. Returns its
    /// length.
    pub fn failure_reason(&self, text: &mut [u8]) -> usize {
        self.shared.reason(text)
    }

    /// Ask the firmware for permission to collapse its power. Needs all
    /// buffers back and all commands answered. Afterward the secure world
    /// may suspend the processor. A dropped call may be repeated.
    pub async fn suspend<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        mut sink: impl FnMut(Event<P>),
    ) -> Result<()> {
        self.expect(&[State::Ready, State::Suspending])?;
        if self.state == State::Ready {
            let live = |f: &Flight<P>| self.live(f.session);
            if self.flights.iter().flatten().any(live)
                || self.sessions.iter().flatten().any(|s| s.pending.is_some())
            {
                return Err(Invalid::Busy.into());
            }
            self.answer = None;
            self.command(h, &Packet::prepare_collapse())?;
            enter(h, &mut self.state, State::Suspending);
        }
        let bound = self.timeouts.collapse;
        self.answered(h, Wait::Collapse, bound, &mut sink)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Repeat the handshake after the secure world resumed the processor.
    /// Queues and sessions survive. A dropped call may be repeated.
    pub async fn resume<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.expect(&[State::Suspended, State::Resuming])?;
        enter(h, &mut self.state, State::Resuming);
        self.handshake(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Forget the firmware. Call it after the secure world has shut the
    /// processor down: only that ends its access to memory. Sessions end,
    /// their buffers come back from [`Self::reclaim`], and
    /// [`Self::start`] is possible again.
    pub fn halted<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.sessions = [None; S];
        self.firmware = None;
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
}
