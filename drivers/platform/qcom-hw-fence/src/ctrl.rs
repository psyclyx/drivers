//! The table, the clients and the SoCCP.
use crate::layout::{Area, Config, Layout, supported};
use crate::queue::{Message, WORDS};
use crate::regs::{
    APPS, CLEAR_ON_READ, CONFIG, NONE, RECV_ID, RECV_SIGNAL_ENABLE, SEND, SOCCP, frame, route,
};
use crate::table::{
    CLIENT_DATA, CONTEXT, CONTROLLER, COUNT, CREATED, ERROR, FLAGS, JOIN, LOCK, NATIVE,
    NATIVE_OWNED, OURS, OWNER, PARENT_COUNT, PARENTS, PENDING, PLACES, REFERENCES, SEQNO,
    SIGNALLED, SYNX, SYNX_OWNED, THEIRS, VALID, WAITED, WAITERS, clear, give, is, signalled,
};
use crate::{
    Child, Client, Event, Fault, Fence, Invalid, Joined, Notice, Owner, Platform, RESET, Region,
    Reset, Result, Shared, State, Wait,
};
use hw::{Barrier, Clock, Instant, Mmio};

/// `HW_FENCE_TX_QUEUE` and `HW_FENCE_RX_QUEUE`.
const TX: u32 = 1;
const RX: u32 = 2;
/// Their places in an area.
const SENT: usize = 0;
const RECEIVED: usize = 1;

/// `enum payload_type`.
const FENCE: u16 = 1;
const FAILED: u16 = 2;
const STARTED: u16 = 3;
const RESTARTED: u16 = 4;
const POWER: u16 = 0x21;

/// `HW_FENCE_IPCC_MAX_LOOPS`.
const SIGNALS: usize = 100;

/// A handle's mark (`SYNX_HW_FENCE_HANDLE_FLAG`), table number and index.
const MARK: u32 = 1 << 31;
const INDEX: u32 = 0xffff;

pub(crate) const fn handle(index: u32) -> u32 {
    MARK | index
}

/// The entry a handle names. Other tables belong to other virtual machines.
pub(crate) const fn index(handle: u32) -> Option<u32> {
    if handle & !INDEX == MARK {
        Some(handle & INDEX)
    } else {
        None
    }
}

/// The fence table, seen from the application processors.
#[derive(Debug)]
pub struct Controller<M, D, P> {
    /// The interrupt controller.
    frames: M,
    memory: D,
    platform: P,
    cfg: Config,
    layout: Layout,
    state: State,
    /// It has crashed or been stopped since the memory was set up.
    restarted: bool,
    /// A lock was never given back.
    stuck: bool,
    /// Clients that are registered, by number.
    registered: u64,
    /// Those of them whose errors come to the caller.
    errors: u64,
    /// The display's side of the interrupt controller is set up.
    display: bool,
    votes: u32,
    awake: bool,
    /// What the SoCCP was last asked to be.
    asked: bool,
    waiting: Option<(Wait, Instant)>,
}

impl<M: Mmio, D: Shared, P: Platform> Controller<M, D, P> {
    /// Touches nothing. `frames` is the whole interrupt controller
    /// (`qcom,ipcc-reg`), and the memory has [`Config::bytes`].
    pub fn new(frames: M, memory: D, platform: P, cfg: Config) -> Result<Self> {
        let layout = Layout::check(&cfg)?;
        if memory.len() < cfg.bytes() || !memory.bus_addr().is_aligned(4096) {
            return Err(Invalid::Memory.into());
        }
        Ok(Self {
            frames,
            memory,
            platform,
            cfg,
            layout,
            state: State::Cold,
            restarted: false,
            stuck: false,
            registered: 0,
            errors: 0,
            display: false,
            votes: 0,
            awake: false,
            asked: false,
            waiting: None,
        })
    }

    /// Set the memory up and let the SoCCP's interrupts through. Once, and
    /// before the SoCCP sees the memory (`hw_fence_init()`).
    pub fn start<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Cold {
            return Err(Invalid::State.into());
        }
        let len = self.memory.len();
        self.memory.zero(0, len);
        self.lay_out(Layout::control());
        // Linux writes a client's headers when it registers. The SoCCP is
        // running by then.
        for client in self.layout.clients() {
            let area = self.layout.area(client)?;
            self.lay_out(area);
        }
        h.fence(hw::Fence::DmaWrite);
        self.listen(APPS, SOCCP, 0);
        self.state = State::Down;
        Ok(())
    }

    fn lay_out(&mut self, area: Area) {
        for (i, w) in area.header().into_iter().enumerate() {
            self.memory.write_u32_le(area.at + i * 4, w);
        }
        for i in 0..area.queues {
            let kind = if i == SENT { TX } else { RX };
            area.queue(i).init(&mut self.memory, kind);
        }
    }

    // ---- the interrupt controller ----------------------------------------

    /// Let a signal from `sender` through to `receiver`
    /// (`hw_fence_ipcc_enable_protocol()`, `_enable_client_signal_pair()`).
    fn listen(&self, receiver: u32, sender: u32, signal: u32) {
        let frame = self.frames.window(frame(receiver));
        frame.write(CONFIG, CLEAR_ON_READ);
        frame.write(RECV_SIGNAL_ENABLE, route(sender, signal));
    }

    /// What was written to the memory is visible before the signal is.
    fn ring<H: Barrier + ?Sized>(&self, h: &H, receiver: u32, signal: u32) {
        h.fence(hw::Fence::DmaWrite);
        let frame = self.frames.window(frame(APPS));
        frame.write(SEND, route(receiver, signal));
    }

    /// The interrupt. Tells whether to [`poll`](Self::poll), and clears it
    /// (`hw_fence_ipcc_get_signaled_clients_mask()`).
    #[must_use]
    pub fn take_irq(&self) -> bool {
        let frame = self.frames.window(frame(APPS));
        let mut ours = false;
        for _ in 0..SIGNALS {
            match frame.read(RECV_ID) {
                NONE => break,
                id => ours |= id == route(SOCCP, 0),
            }
        }
        ours
    }

    // ---- the SoCCP -------------------------------------------------------

    /// How far the SoCCP is.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// The SoCCP has started (`QCOM_SSR_AFTER_POWERUP`). It is told that
    /// the memory is there. Fences can be created after [`Event::Ready`].
    pub fn started<H: Barrier + Clock + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Down {
            return Err(Invalid::State.into());
        }
        let kind = if self.restarted { RESTARTED } else { STARTED };
        // linux: hw_fence_update_queue_payload() with nothing but a type
        let message = self.message(kind, [0; 10]);
        self.ask(h, &message, Wait::Boot)?;
        self.state = State::Starting;
        Ok(())
    }

    fn message(&self, kind: u16, body: [u32; 10]) -> Message {
        let mut m = [0; WORDS as usize];
        m[0] = WORDS * 4;
        // Version 1.0.
        m[1] = u32::from(kind) | 0x100 << 16;
        // The error code is behind the body, and this side sends none.
        m[2..12].copy_from_slice(&body);
        let time = self.platform.time();
        m[13] = time as u32;
        m[14] = (time >> 32) as u32;
        m
    }

    fn ask<H: Barrier + Clock + ?Sized>(
        &mut self,
        h: &H,
        message: &Message,
        what: Wait,
    ) -> Result<()> {
        let queue = Layout::control().queue(SENT);
        queue.push(&mut self.memory, h, message)?;
        self.ring(h, SOCCP, 0);
        let bound = match what {
            Wait::Boot => self.cfg.timeouts.boot,
            Wait::Power => self.cfg.timeouts.power,
        };
        self.waiting = Some((what, bound.deadline(h.now())));
        Ok(())
    }

    /// The next thing the SoCCP has said. The interrupt is only a hint:
    /// call this until it returns `None` after each, and at
    /// [`deadline`](Self::deadline) (`_process_ctrl_rx_queue()`).
    pub fn poll<H: Barrier + Clock + ?Sized>(&mut self, h: &H) -> Result<Option<Event>> {
        if core::mem::take(&mut self.stuck) {
            return Ok(Some(Event::Stuck));
        }
        if matches!(self.state, State::Cold | State::Stopping | State::Down) {
            return Ok(None);
        }
        let queue = Layout::control().queue(RECEIVED);
        while let Some(m) = queue.pop(&mut self.memory, h)? {
            if let Some(event) = self.heard(h, &m)? {
                return Ok(Some(event));
            }
        }
        match self.waiting {
            Some((what, until)) if h.now() >= until => {
                self.waiting = None;
                Ok(Some(Event::Unanswered(what)))
            }
            _ => Ok(None),
        }
    }

    fn heard<H: Barrier + Clock + ?Sized>(&mut self, h: &H, m: &Message) -> Result<Option<Event>> {
        let wide = |i: usize| u64::from(m[i]) | u64::from(m[i + 1]) << 32;
        let answered = |s: &mut Self, what| {
            if s.waiting.is_some_and(|w| w.0 == what) {
                s.waiting = None;
            }
        };
        match m[1] as u16 {
            // linux: _process_fence_error_payload()
            FAILED => Ok(u32::try_from(wide(10))
                .ok()
                .and_then(|n| self.layout.client(n))
                .filter(|c| self.is(*c))
                .map(|client| Event::Failed {
                    client,
                    handle: m[6],
                    context: wide(2),
                    seqno: wide(4),
                    error: m[12],
                })),
            // An answer to a message from before a crash cannot come: the
            // queues were emptied.
            STARTED | RESTARTED if self.state == State::Starting => {
                answered(self, Wait::Boot);
                self.state = State::Ready;
                // Votes from before a crash still count.
                self.settle(h)?;
                Ok(Some(Event::Ready))
            }
            STARTED | RESTARTED => Ok(None),
            // linux: _process_power_state_soccp_payload()
            POWER => {
                let on = m[5] != 0;
                if on == self.asked {
                    answered(self, Wait::Power);
                }
                if m[2] == 0 {
                    self.awake = on;
                    return Ok(Some(Event::Awake(on)));
                }
                if on == self.asked {
                    // The next vote asks again.
                    self.asked = self.awake;
                }
                Ok(Some(Event::Refused { on, code: m[2] }))
            }
            kind => Err(Fault::Message(kind).into()),
        }
    }

    /// When to [`poll`](Self::poll) again without an interrupt.
    #[must_use]
    pub fn deadline(&self) -> Option<Instant> {
        self.waiting.map(|w| w.1)
    }

    /// Keep the SoCCP awake, or withdraw that. Votes add up. A client's
    /// hardware must not signal or wait while there is none
    /// (`hw_fence_utils_set_power_vote()`).
    pub fn vote<H: Barrier + Clock + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.votes = if on {
            self.votes.checked_add(1)
        } else {
            self.votes.checked_sub(1)
        }
        .ok_or(Invalid::Unbalanced)?;
        self.settle(h)
    }

    /// linux: `_set_intended_soccp_state()`, `_set_soccp_fw_state_v2()`
    fn settle<H: Barrier + Clock + ?Sized>(&mut self, h: &H) -> Result<()> {
        let on = self.votes > 0;
        if self.state != State::Ready || on == self.asked {
            return Ok(());
        }
        let mut body = [0; 10];
        body[3] = u32::from(on);
        let message = self.message(POWER, body);
        self.ask(h, &message, Wait::Power)?;
        self.asked = on;
        Ok(())
    }

    /// Whether the SoCCP has said that it is awake.
    #[must_use]
    pub const fn is_awake(&self) -> bool {
        self.awake
    }

    /// The SoCCP is about to stop, or has crashed
    /// (`QCOM_SSR_BEFORE_SHUTDOWN`). It holds no lock after this.
    pub fn stopping<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Cold {
            return Err(Invalid::State.into());
        }
        self.state = State::Stopping;
        self.restarted = true;
        self.waiting = None;
        // linux: hw_fence_ssr_cleanup_lock(), which looks only at the
        // queues of those who wait for the locked fence
        let l = self.layout;
        let entries = (0..l.fences).map(|i| l.entry(i) + LOCK);
        for at in entries.chain(l.locks()) {
            if self.memory.read_u32_le(at) == THEIRS {
                self.unlock(h, at);
            }
        }
        Ok(())
    }

    /// The SoCCP is in reset (`QCOM_SSR_AFTER_SHUTDOWN`). Every fence it
    /// would have signalled is signalled with [`RESET`], except those of
    /// synx, which does that itself.
    pub fn stopped<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        mut tell: impl FnMut(Notice),
    ) -> Result<()> {
        if self.state != State::Stopping {
            return Err(Invalid::State.into());
        }
        self.state = State::Down;
        self.awake = false;
        self.asked = false;
        let control = Layout::control();
        control.queue(SENT).drop_unread(&mut self.memory);
        control.queue(RECEIVED).drop_written(&mut self.memory);
        h.fence(hw::Fence::Full);
        // linux: hw_fence_ssr_cleanup_table()
        for i in 0..self.layout.fences {
            let at = self.layout.entry(i);
            let live = self.memory.read_u32_le(at + VALID) != 0;
            if live && self.memory.read_u32_le(at + OWNER) != SYNX_OWNED {
                self.finish(h, i, RESET, false, true, &mut tell);
            }
        }
        Ok(())
    }

    // ---- locks -----------------------------------------------------------

    /// Others hold a lock for a few accesses. If it does not come free, the
    /// holder is dead, and as this side may be the one that has to say so,
    /// it takes the lock and stops believing in the SoCCP.
    fn lock(&mut self, at: usize) {
        for _ in 0..self.cfg.spins {
            if self.memory.compare_exchange(at, 0, OURS) == 0 {
                return;
            }
            core::hint::spin_loop();
        }
        self.memory.write_u32_le(at, OURS);
        self.state = State::Stopping;
        self.restarted = true;
        self.waiting = None;
        self.stuck = true;
    }

    fn unlock<H: Barrier + ?Sized>(&mut self, h: &H, at: usize) {
        // What was read under the lock counts too.
        h.fence(hw::Fence::Full);
        self.memory.write_u32_le(at, 0);
        self.platform.unlocked();
    }

    // ---- clients ---------------------------------------------------------

    fn is(&self, client: Client) -> bool {
        self.layout
            .number(client)
            .is_ok_and(|n| self.registered & 1 << n != 0)
    }

    fn known(&self, client: Client) -> Result<u32> {
        let number = self.layout.number(client)?;
        if self.registered & 1 << number == 0 {
            return Err(Invalid::Registration.into());
        }
        Ok(number)
    }

    /// A client's driver is there (`msm_hw_fence_register()`). The region
    /// is what its hardware or firmware is told. With `errors`, fences that
    /// fail are reported to the caller and not put in its receive queue
    /// (`msm_hw_fence_register_error_cb()`).
    pub fn register(&mut self, client: Client, errors: bool) -> Result<Region> {
        supported(client)?;
        let number = self.layout.number(client)?;
        if self.state == State::Cold || self.registered & 1 << number != 0 {
            return Err(Invalid::Registration.into());
        }
        if matches!(client, Client::Display(_)) && !self.display {
            // linux: hw_fence_ipcc_enable_client_signal_pairs(). The others
            // set their own side up.
            for i in 0..self.layout.shares[1].clients {
                let to = Client::Display(i).route();
                for sender in [APPS, SOCCP] {
                    self.listen(to.id, sender, to.signal);
                }
            }
            self.display = true;
        }
        self.registered |= 1 << number;
        if errors {
            self.errors |= 1 << number;
        }
        let area = self.layout.area(client)?;
        Ok(Region {
            offset: area.at,
            bus: self.memory.bus_addr_at(area.at),
            len: area.len,
        })
    }

    /// It is gone (`msm_hw_fence_deregister()`). [`reset`](Self::reset) it
    /// before, or its fences stay.
    pub fn unregister(&mut self, client: Client) -> Result<()> {
        let number = self.known(client)?;
        self.registered &= !(1 << number);
        self.errors &= !(1 << number);
        Ok(())
    }

    /// The client's hardware was reset (`msm_hw_fence_reset_client()`). Its
    /// queues are emptied, it waits for nothing any more, and what it would
    /// have signalled is signalled.
    pub fn reset<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        how: Reset,
        mut tell: impl FnMut(Notice),
    ) -> Result<()> {
        let number = self.known(client)?;
        let area = self.layout.area(client)?;
        area.queue(SENT).drop_unread(&mut self.memory);
        if client.route().queued {
            let lock = self.layout.lock(number);
            self.lock(lock);
            area.queue(RECEIVED).drop_written(&mut self.memory);
            self.unlock(h, lock);
        }
        h.fence(hw::Fence::Full);
        // linux: hw_fence_utils_cleanup_fence(), which does both in one go
        // and so may wake the client through a join of its own fences.
        for i in 0..self.layout.fences {
            let at = self.layout.entry(i);
            if self.memory.read_u32_le(at + VALID) == 0 {
                continue;
            }
            self.lock(at + LOCK);
            let waiters = self.memory.read_u64_le(at + WAITERS);
            if waiters & 1 << number != 0 {
                let rest = waiters & !(1 << number);
                self.memory.write_u64_le(at + WAITERS, rest);
                if how.release {
                    let _ = self.put(h, at, COUNT);
                }
            }
            self.unlock(h, at + LOCK);
        }
        for i in 0..self.layout.fences {
            let at = self.layout.entry(i);
            let live = self.memory.read_u32_le(at + VALID) != 0;
            if live && self.memory.read_u32_le(at + OWNER) == number {
                self.finish(h, i, how.error, true, true, &mut tell);
                if how.release {
                    let _ = self.give_back(h, i, COUNT);
                }
            }
        }
        Ok(())
    }

    // ---- fences ----------------------------------------------------------

    /// Check that the fence is the one in its entry.
    fn at(&self, fence: &Fence) -> Result<usize> {
        let at = self.layout.entry(fence.index);
        if fence.index < self.layout.fences && is(&self.memory, at, fence) {
            Ok(at)
        } else {
            Err(Invalid::Fence.into())
        }
    }

    /// Give a reference back, under the entry's lock.
    fn put<H: Barrier + ?Sized>(&mut self, h: &H, at: usize, kind: u32) -> Result<()> {
        let have = self.memory.read_u32_le(at + REFERENCES);
        // The entry stays, as a sign that somebody counts wrong.
        let left = give(have, kind).ok_or(Invalid::Unbalanced)?;
        self.memory.write_u32_le(at + REFERENCES, left);
        if left == 0 {
            clear(&mut self.memory, h, at);
            self.memory.write_u32_le(at + VALID, 0);
        }
        Ok(())
    }

    /// linux: `hw_fence_destroy_refcount()`
    fn give_back<H: Barrier + ?Sized>(&mut self, h: &H, index: u32, kind: u32) -> Result<()> {
        let at = self.layout.entry(index);
        self.lock(at + LOCK);
        let done = self.put(h, at, kind);
        self.unlock(h, at + LOCK);
        done
    }

    /// Make a fence (`msm_hw_fence_create()`). No other has the same
    /// context and number. The caller holds a reference.
    pub fn create<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        owner: Owner,
        context: u64,
        seqno: u64,
    ) -> Result<Fence> {
        let (owner, references) = match owner {
            Owner::Client(c) => (self.known(c)?, CONTROLLER | 1),
            Owner::Synx => (SYNX_OWNED, CONTROLLER | 1),
            Owner::Native => (NATIVE_OWNED, 1),
        };
        self.make(h, owner, references, context, seqno, 0, 0)
    }

    #[expect(clippy::too_many_arguments, reason = "an entry has as many fields")]
    fn make<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        owner: u32,
        references: u32,
        context: u64,
        seqno: u64,
        pending: u32,
        waiters: u64,
    ) -> Result<Fence> {
        if self.state != State::Ready {
            return Err(Invalid::NotReady.into());
        }
        let size = self.layout.fences;
        let first = self.layout.first(context, seqno);
        // linux: _hw_fence_lookup_and_create_range()
        for step in 0..size {
            let index = (first + step) % size;
            let at = self.layout.entry(index);
            let fence = Fence {
                index,
                context,
                seqno,
            };
            // Only this side ever takes an entry. The SoCCP may free it
            // while we look, which the lock settles.
            if self.memory.read_u32_le(at + VALID) != 0 {
                if is(&self.memory, at, &fence) {
                    self.lock(at + LOCK);
                    let same = is(&self.memory, at, &fence);
                    self.unlock(h, at + LOCK);
                    if same {
                        return Err(Invalid::Exists.into());
                    }
                }
                continue;
            }
            self.lock(at + LOCK);
            clear(&mut self.memory, h, at);
            let m = &mut self.memory;
            m.write_u64_le(at + CONTEXT, context);
            m.write_u64_le(at + SEQNO, seqno);
            m.write_u64_le(at + WAITERS, waiters);
            m.write_u32_le(at + OWNER, owner);
            m.write_u64_le(at + CREATED, self.platform.time());
            m.write_u32_le(at + REFERENCES, references);
            m.write_u32_le(at + PENDING, pending);
            // linux: _reserve_hw_fence() says so first. The SoCCP may read
            // an entry it was not told of when it looks for leftovers.
            h.fence(hw::Fence::DmaWrite);
            self.memory.write_u32_le(at + VALID, 1);
            self.unlock(h, at + LOCK);
            return Ok(fence);
        }
        Err(Invalid::TableFull.into())
    }

    /// Give this side's reference back (`msm_hw_fence_destroy_with_handle()`).
    pub fn release<H: Barrier + ?Sized>(&mut self, h: &H, fence: Fence) -> Result<()> {
        self.at(&fence)?;
        self.give_back(h, fence.index, COUNT)
    }

    /// The fence behind a handle that a client's hardware or the SoCCP has
    /// named. It is only valid while somebody holds a reference.
    pub fn find(&self, handle: u32) -> Result<Fence> {
        let index = index(handle).filter(|i| *i < self.layout.fences);
        let index = index.ok_or(Invalid::Fence)?;
        let at = self.layout.entry(index);
        if self.memory.read_u32_le(at + VALID) == 0 {
            return Err(Invalid::Fence.into());
        }
        Ok(Fence {
            index,
            context: self.memory.read_u64_le(at + CONTEXT),
            seqno: self.memory.read_u64_le(at + SEQNO),
        })
    }

    /// The error a fence was signalled with, 0 for none, or `None` if it was
    /// not signalled (`hw_fence_get_flags_error()`).
    pub fn status<H: Barrier + ?Sized>(&self, h: &H, fence: &Fence) -> Result<Option<u32>> {
        let at = self.at(fence)?;
        if !signalled(&self.memory, at) {
            return Ok(None);
        }
        h.fence(hw::Fence::DmaRead);
        Ok(Some(self.memory.read_u32_le(at + ERROR)))
    }

    /// The kernel's own fence stands behind this one and will be signalled
    /// too. Keeps the entry until [`native_signalled`](Self::native_signalled)
    /// (`hw_fence_add_callback()`).
    pub fn attach_native<H: Barrier + ?Sized>(&mut self, h: &H, fence: &Fence) -> Result<()> {
        let at = self.at(fence)?;
        self.change(h, at, |m| {
            let have = m.read_u32_le(at + REFERENCES);
            m.write_u32_le(at + REFERENCES, have | NATIVE);
        });
        Ok(())
    }

    /// It was signalled (`msm_hw_fence_signal_callback()`). If the SoCCP
    /// has not signalled this one yet, its waiters are told now. The SoCCP
    /// still does its part when the hardware comes to it.
    pub fn native_signalled<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        fence: Fence,
        error: u32,
        mut tell: impl FnMut(Notice),
    ) -> Result<()> {
        let at = self.at(&fence)?;
        if self.memory.read_u32_le(at + REFERENCES) & NATIVE == 0 {
            return Err(Invalid::Unbalanced.into());
        }
        self.finish(h, fence.index, error, false, false, &mut tell);
        self.give_back(h, fence.index, NATIVE)
    }

    /// Signal it from this side, on behalf of a client
    /// (`synx_hwfence_signal()` without `SYNX_SIGNAL_DELAYED`). If it was
    /// signalled before, only the SoCCP's reference is given back.
    pub fn signal<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        fence: &Fence,
        error: u32,
        mut tell: impl FnMut(Notice),
    ) -> Result<()> {
        self.known(client)?;
        self.at(fence)?;
        // The display's hardware also signals it, and then the SoCCP gives
        // its reference back.
        let release = !self.layout.area(client)?.queue(SENT).watermark;
        self.finish(h, fence.index, error, release, release, &mut tell);
        Ok(())
    }

    /// The fence of synx that waits for this one (`hw_fence_update_hsynx()`).
    /// See [`Notice::Synx`].
    pub fn link_synx<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        fence: &Fence,
        synx: u32,
    ) -> Result<()> {
        let at = self.at(fence)?;
        let old = self.memory.read_u32_le(at + SYNX);
        if synx == 0 || (old != 0 && old != synx) {
            return Err(Invalid::Exists.into());
        }
        let time = self.platform.time();
        self.change(h, at, |m| {
            m.write_u32_le(at + SYNX, synx);
            m.write_u64_le(at + WAITED, time);
        });
        Ok(())
    }

    /// A value that comes with the fence in the receive queues
    /// (`hw_fence_update_client_data()`).
    pub fn set_client_data<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        fence: &Fence,
        data: u64,
    ) -> Result<()> {
        let at = self.at(fence)?;
        self.change(h, at, |m| m.write_u64_le(at + CLIENT_DATA, data));
        Ok(())
    }

    fn change<H: Barrier + ?Sized>(&mut self, h: &H, at: usize, f: impl FnOnce(&mut D)) {
        self.lock(at + LOCK);
        f(&mut self.memory);
        self.unlock(h, at + LOCK);
    }

    /// The client waits for the fence
    /// (`_hw_fence_register_wait_with_hash()`). Takes a reference, which
    /// the caller [`release`](Self::release)s when the client is done with
    /// the handle.
    ///
    /// Returns what [`status`](Self::status) does. If the fence was
    /// signalled already, the display and the camera are told now; the GPU
    /// is not, and the caller lets it go on.
    pub fn wait<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        fence: &Fence,
        mut tell: impl FnMut(Notice),
    ) -> Result<Option<u32>> {
        let number = self.known(client)?;
        let at = self.at(fence)?;
        if self.state != State::Ready {
            return Err(Invalid::NotReady.into());
        }
        if self.memory.read_u32_le(at + OWNER) == number {
            // It would wake itself. Linux takes this as a wish to signal
            // the fence again, which only reusable fences know.
            return Err(Invalid::Client.into());
        }
        self.lock(at + LOCK);
        let m = &mut self.memory;
        let have = m.read_u32_le(at + REFERENCES);
        let full = have & COUNT == COUNT;
        let done = signalled(m, at);
        let error = m.read_u32_le(at + ERROR);
        if !full {
            let waiters = m.read_u64_le(at + WAITERS);
            m.write_u64_le(at + WAITERS, waiters | 1 << number);
            m.write_u64_le(at + WAITED, self.platform.time());
            m.write_u32_le(at + REFERENCES, have + 1);
        }
        self.unlock(h, at + LOCK);
        if full {
            return Err(Invalid::Unbalanced.into());
        }
        if done && !self.wake(h, number, fence.index, error, true, &mut tell) {
            // Linux leaves the client among the waiters, and gives the
            // reference back once more when it is reset.
            self.lock(at + LOCK);
            let waiters = self.memory.read_u64_le(at + WAITERS);
            self.memory
                .write_u64_le(at + WAITERS, waiters & !(1 << number));
            let _ = self.put(h, at, COUNT);
            self.unlock(h, at + LOCK);
            return Err(Invalid::QueueFull.into());
        }
        Ok(done.then_some(error))
    }

    /// The client waits for all of `children` (`hw_fence_process_fence_array()`).
    /// The caller holds a reference to each, and gets one to the join.
    pub fn join<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        context: u64,
        seqno: u64,
        children: &[Child],
        mut tell: impl FnMut(Notice),
    ) -> Result<Joined> {
        let number = self.known(client)?;
        let pending = u32::try_from(children.len()).map_err(|_| Invalid::Config)?;
        if pending == 0 {
            return Err(Invalid::Empty.into());
        }
        // Everything that can be wrong, before anything is changed. Only
        // this side adds parents, so there is still room later.
        for (i, child) in children.iter().enumerate() {
            let Child::Fence(fence) = child else { continue };
            let at = self.at(fence)?;
            if self.memory.read_u32_le(at + OWNER) == JOIN {
                return Err(Invalid::Nested.into());
            }
            let before = children[..i].iter().filter(|c| *c == child).count();
            let have = self.memory.read_u32_le(at + PARENT_COUNT) as usize;
            if have + before + 1 >= PLACES {
                return Err(Invalid::Parents.into());
            }
        }
        let join = self.make(
            h,
            JOIN,
            CONTROLLER | 1,
            context,
            seqno,
            pending,
            1 << number,
        )?;
        let mut done = None;
        for child in children {
            let error = match child {
                Child::Signalled(error) => Some(*error),
                Child::Fence(fence) => self.adopt(h, fence.index, join.index),
            };
            if let Some(error) = error {
                done = self.count_down(h, join.index, error).or(done);
            }
        }
        // Else the SoCCP wakes the client, or has done so.
        if let Some(all) = done {
            // If the queue is full the caller hears of it.
            self.wake(h, number, join.index, all.error, true, &mut tell);
            let _ = self.give_back(h, join.index, CONTROLLER);
        }
        Ok(Joined {
            fence: join,
            signalled: done.map(|d| d.error),
        })
    }

    /// Note the join in its child, or return the child's error if there is
    /// nothing to wait for.
    fn adopt<H: Barrier + ?Sized>(&mut self, h: &H, child: u32, join: u32) -> Option<u32> {
        let at = self.layout.entry(child);
        self.lock(at + LOCK);
        let m = &mut self.memory;
        let error = if signalled(m, at) {
            Some(m.read_u32_le(at + ERROR))
        } else {
            let count = m.read_u32_le(at + PARENT_COUNT);
            let place = at + PARENTS + (count as usize).min(PLACES - 1) * 8;
            m.write_u64_le(place, u64::from(join));
            m.write_u32_le(at + PARENT_COUNT, count + 1);
            None
        };
        self.unlock(h, at + LOCK);
        error
    }

    /// One child of a join is signalled. Returns the join's end if it was
    /// the last (`_update_and_get_join_fence_signal_status()`).
    fn count_down<H: Barrier + ?Sized>(&mut self, h: &H, join: u32, error: u32) -> Option<End> {
        let at = self.layout.entry(join);
        self.lock(at + LOCK);
        let m = &mut self.memory;
        let error = m.read_u32_le(at + ERROR) | error;
        let pending = m.read_u32_le(at + PENDING).saturating_sub(1);
        let flags = m.read_u64_le(at + FLAGS);
        let valid = m.read_u32_le(at + VALID) != 0 && m.read_u32_le(at + OWNER) == JOIN;
        let end = if valid && !signalled(m, at) {
            m.write_u32_le(at + ERROR, error);
            m.write_u32_le(at + PENDING, pending);
            if pending == 0 {
                // Linux leaves the flag clear, and wakes the client once
                // more if the SoCCP crashes.
                m.write_u64_le(at + FLAGS, flags | SIGNALLED);
            }
            (pending == 0).then(|| End {
                error,
                waiters: m.read_u64_le(at + WAITERS),
                synx: m.read_u32_le(at + SYNX),
            })
        } else {
            None
        };
        self.unlock(h, at + LOCK);
        end
    }

    /// Signal an entry unless it is (`_signal_fence_if_unsignaled()`).
    /// `release` gives the SoCCP's reference back, `synx` tells synx.
    fn finish<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        index: u32,
        error: u32,
        release: bool,
        synx: bool,
        tell: &mut impl FnMut(Notice),
    ) {
        let at = self.layout.entry(index);
        self.lock(at + LOCK);
        let m = &mut self.memory;
        let flags = m.read_u64_le(at + FLAGS);
        let release = release && m.read_u32_le(at + REFERENCES) & CONTROLLER != 0;
        let first = !signalled(m, at);
        let end = End {
            error,
            waiters: m.read_u64_le(at + WAITERS),
            synx: m.read_u32_le(at + SYNX),
        };
        let mut parents = [None; PLACES];
        if first {
            let count = m.read_u32_le(at + PARENT_COUNT) as usize;
            for (i, parent) in parents.iter_mut().enumerate().take(count) {
                let index = m.read_u64_le(at + PARENTS + i * 8);
                *parent = u32::try_from(index)
                    .ok()
                    .filter(|i| *i < self.layout.fences);
            }
            m.write_u32_le(at + ERROR, error);
            m.write_u32_le(at + PARENT_COUNT, 0);
            m.write_u64_le(at + FLAGS, flags | SIGNALLED);
        }
        self.unlock(h, at + LOCK);
        if first {
            // linux: _signal_parent_fences()
            for parent in parents.into_iter().flatten() {
                if let Some(end) = self.count_down(h, parent, error) {
                    self.wake_all(h, parent, end, true, tell);
                    let _ = self.give_back(h, parent, CONTROLLER);
                }
            }
            self.wake_all(h, index, end, synx, tell);
        }
        if release {
            let _ = self.give_back(h, index, CONTROLLER);
        }
    }

    /// linux: `_signal_all_wait_clients()`
    fn wake_all<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        index: u32,
        end: End,
        synx: bool,
        tell: &mut impl FnMut(Notice),
    ) {
        for number in 1..u64::BITS {
            if end.waiters & self.registered & 1 << number != 0 {
                self.wake(h, number, index, end.error, false, tell);
            }
        }
        let owner = self.memory.read_u32_le(self.layout.entry(index) + OWNER);
        if synx && end.synx != 0 && owner != SYNX_OWNED {
            tell(Notice::Synx {
                synx: end.synx,
                error: end.error,
            });
        }
    }

    /// Tell one client that a fence is signalled, `late` if it was before
    /// the client asked. False if its queue is full (`_fence_ctl_signal()`).
    fn wake<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        number: u32,
        index: u32,
        error: u32,
        late: bool,
        tell: &mut impl FnMut(Notice),
    ) -> bool {
        let Some(client) = self.layout.client(number) else {
            return true;
        };
        let at = self.layout.entry(index);
        let fence = Fence {
            index,
            context: self.memory.read_u64_le(at + CONTEXT),
            seqno: self.memory.read_u64_le(at + SEQNO),
        };
        if error != 0 && self.errors & 1 << number != 0 {
            tell(Notice::Failed {
                client,
                fence,
                error,
            });
            return true;
        }
        let to = client.route();
        if if late { to.queued_late } else { to.queued } {
            let data = self.memory.read_u64_le(at + CLIENT_DATA);
            let message = self.fence_message(&fence, error, data);
            let lock = self.layout.lock(number);
            self.lock(lock);
            let queue = self.layout.area(client).map(|a| a.queue(RECEIVED));
            let sent = queue.and_then(|q| q.push(&mut self.memory, h, &message));
            self.unlock(h, lock);
            if sent.is_err() {
                tell(Notice::Lost {
                    client,
                    fence,
                    error,
                });
                return false;
            }
        }
        if to.rung_late || !late {
            self.ring(h, to.id, to.signal);
        }
        true
    }

    fn fence_message(&self, fence: &Fence, error: u32, data: u64) -> Message {
        let mut body = [0; 10];
        let words = [fence.context, fence.seqno, fence.handle().into(), 0, data];
        for (i, w) in words.into_iter().enumerate() {
            body[i * 2] = w as u32;
            body[i * 2 + 1] = (w >> 32) as u32;
        }
        let mut m = self.message(FENCE, body);
        m[12] = error;
        m
    }

    // ---- transmit queues -------------------------------------------------

    /// Put a fence in the client's transmit queue, as its hardware would
    /// when it is done (`msm_hw_fence_update_txq()`). The SoCCP looks there
    /// when the hardware rings, or with `ring`, now
    /// (`msm_hw_fence_trigger_signal()`).
    ///
    /// The client's hardware does not write there meanwhile.
    pub fn post<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        fence: &Fence,
        error: u32,
        ring: bool,
    ) -> Result<()> {
        self.known(client)?;
        self.at(fence)?;
        let message = self.fence_message(fence, error, 0);
        let queue = self.layout.area(client)?.queue(SENT);
        queue.push(&mut self.memory, h, &message)?;
        if ring {
            // As the client, not as us: the SoCCP goes by the sender.
            h.fence(hw::Fence::DmaWrite);
            let to = client.route();
            let frame = self.frames.window(frame(to.id));
            frame.write(SEND, route(SOCCP, to.signal));
        }
        Ok(())
    }

    /// Give a fence that is first or second in the transmit queue an error
    /// and make it the first (`msm_hw_fence_update_txq_error()`). The
    /// client's hardware is stopped.
    pub fn fail_posted<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        fence: &Fence,
        error: u32,
    ) -> Result<()> {
        self.known(client)?;
        let queue = self.layout.area(client)?.queue(SENT);
        queue.fail(&mut self.memory, h, fence.handle(), error)
    }

    /// How many more fences the transmit queue takes. The GPU's firmware
    /// does not look (`kgsl_hw_fence_tx_slot_available()`).
    pub fn room(&self, client: Client) -> Result<u32> {
        self.known(client)?;
        self.layout.area(client)?.queue(SENT).room(&self.memory)
    }

    /// The memory, the registers and the rest. The SoCCP must be down.
    pub fn into_parts(self) -> (M, D, P) {
        (self.frames, self.memory, self.platform)
    }
}

/// How a fence was signalled, and who wants to know.
#[derive(Debug, Clone, Copy)]
struct End {
    error: u32,
    waiters: u64,
    synx: u32,
}
