//! Link, channel and one request at a time.
//! linux: __qmp_rx_worker, qmp_startup, qmp_send_data, qmp_shutdown in
//! msm_qmp.c, tmecom_process_request in tmecom.c
use crate::{
    Error, Fault, Invalid, Result, Wait,
    wire::{self, DESC, DOWN, MAGIC, MAX, Mailbox, REPLY, REQUEST, UP, desc},
};
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, Fence, Hal, Mmio, lifecycle::enter, time::ms,
    wait::Paced,
};
use qcom_ipcc::Doorbell;

/// Where the channel is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// The engine has published nothing, or nobody looked yet.
    Down,
    /// Our descriptor is published.
    Negotiating,
    /// The link is up, the channel closed.
    Linked,
    /// We opened and wait for the engine.
    Opening,
    /// The engine acknowledged us but has not opened itself.
    HalfOpen,
    /// Messages can pass.
    Open,
    /// We closed and wait for the engine.
    Closing,
}
hw::staged! {
    State {
        Down => Attached,
        Negotiating => Handoff,
        Linked => Handoff,
        Opening => Configured,
        HalfOpen => Configured,
        Open => Running,
        Closing => Stopped,
    }
}

/// Deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Link, channel open and channel close, each.
    pub setup: Bound,
    /// The engine takes a message.
    pub taken: Bound,
    /// The engine answers a message it took.
    pub reply: Bound,
}
impl Timeouts {
    /// linux: `QMP_TOUT_MS`, `tx_tout` of tmecom_probe
    pub const LINUX: Self = Self {
        setup: Bound::new(ms(5000), ms(1)),
        taken: Bound::new(ms(500), ms(1)),
        reply: Bound::new(ms(500), ms(1)),
    };
}

/// The channel to the engine. Owns the shared memory item and the
/// doorbell, not the interrupt.
pub struct Controller<M, D> {
    bell: Doorbell<M>,
    memory: D,
    timeouts: Timeouts,
    state: State,
    out: Mailbox,
    input: Mailbox,
    version: u32,
    /// A reply to a request nobody waits for any more may still come.
    owed: bool,
}

const NONE: Mailbox = Mailbox { offset: 0, size: 0 };

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Bind the SMEM item [`wire::ITEM`] of the engine and its doorbell.
    /// No I/O.
    pub fn new(bell: Doorbell<M>, memory: D, timeouts: Timeouts) -> Result<Self> {
        if memory.len() < DESC || !memory.bus_addr().is_aligned(4) {
            return Err(Invalid::Memory.into());
        }
        Ok(Self {
            bell,
            memory,
            timeouts,
            state: State::Down,
            out: NONE,
            input: NONE,
            version: 0,
            owed: false,
        })
    }
    /// Where the channel is.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Protocol version of the engine, once linked.
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// A request ended without its reply, so the next one is refused until
    /// the late reply arrived or the channel was closed.
    pub const fn owed(&self) -> bool {
        self.owed
    }
    /// Give the memory back while no channel is open.
    #[allow(clippy::result_large_err)]
    pub fn into_memory(self) -> core::result::Result<D, Self> {
        match self.state {
            State::Down | State::Negotiating | State::Linked => Ok(self.memory),
            _ => Err(self),
        }
    }
    fn word(&self, at: usize) -> u32 {
        self.memory.sync_for_cpu(at, 4);
        self.memory.read_u32_le(at)
    }
    fn set(&mut self, at: usize, v: u32) {
        self.memory.write_u32_le(at, v);
        self.memory.sync_for_device(at, 4);
    }
    fn mailbox(&self, at: usize) -> Mailbox {
        Mailbox {
            offset: self.word(at + desc::OFFSET),
            size: self.word(at + desc::SIZE),
        }
    }
    /// Answer the engine's half of a handshake. True if that changed
    /// anything.
    fn acknowledge(&mut self) -> bool {
        let theirs = self.word(desc::REMOTE + desc::CHANNEL);
        let differs = theirs != self.word(desc::REMOTE + desc::CHANNEL_ACK);
        if differs {
            self.set(desc::REMOTE + desc::CHANNEL_ACK, theirs);
        }
        differs
    }
    fn acknowledged(&self, state: u32) -> bool {
        self.word(desc::LOCAL + desc::CHANNEL_ACK) == state
    }
    /// Advance the handshake after an interrupt, or at any other time. The
    /// engine may have been up long before us, so the first call needs no
    /// interrupt. A message without a request waiting for it is dropped.
    pub fn service<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<State> {
        if let Err(e) = self.look(h, &mut [])
            && e != Error::Invalid(Invalid::Buffer)
        {
            return Err(e);
        }
        Ok(self.state)
    }
    /// One pass. Returns the length of a reply that was copied.
    fn look<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        reply: &mut [u8],
    ) -> Result<Option<usize>> {
        if !self.bell.present() {
            return Err(Error::Gone);
        }
        if self.word(desc::MAGIC) != MAGIC {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        let mut ring = false;
        let mut next = self.state;
        let mut out = Ok(None);
        match self.state {
            State::Down => {
                self.link(h)?;
                ring = true;
                next = State::Negotiating;
            }
            State::Negotiating => {
                if self.word(desc::LOCAL + desc::LINK_ACK) == UP {
                    next = State::Linked;
                }
            }
            State::Linked => ring = self.acknowledge(),
            State::Opening | State::HalfOpen => {
                ring = self.acknowledge();
                if self.acknowledged(UP) {
                    let both = self.word(desc::REMOTE + desc::CHANNEL) == UP;
                    next = if both { State::Open } else { State::HalfOpen };
                }
            }
            State::Open => {
                if self.word(desc::REMOTE + desc::CHANNEL) == DOWN {
                    ring = self.acknowledge();
                    next = State::HalfOpen;
                }
                out = self.receive(h, reply);
                ring |= !matches!(out, Ok(None));
            }
            State::Closing => {
                if self.acknowledged(DOWN) {
                    self.owed = false;
                    next = State::Linked;
                }
            }
        }
        if ring {
            self.bell.notify(h);
        }
        if next != self.state {
            enter(h, &mut self.state, next);
        }
        out
    }
    /// Take both mailboxes from the descriptor and publish our half.
    fn link<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        let (input, out) = (self.mailbox(desc::REMOTE), self.mailbox(desc::LOCAL));
        let len = self.memory.len();
        // Linux takes them as they are.
        if !input.fits(len) || !out.fits(len) || !input.apart(out) {
            return Err(Fault::Mailbox.into());
        }
        (self.input, self.out) = (input, out);
        self.version = self.word(desc::VERSION);
        let up = self.word(desc::REMOTE + desc::LINK);
        self.set(desc::REMOTE + desc::LINK_ACK, up);
        for (at, v) in [
            (desc::LINK_ACK, DOWN),
            (desc::CHANNEL, DOWN),
            (desc::CHANNEL_ACK, DOWN),
        ] {
            self.set(desc::LOCAL + at, v);
        }
        h.fence(Fence::DmaWrite);
        self.set(desc::LOCAL + desc::LINK, UP);
        Ok(())
    }
    /// Empty the mailbox of the engine. linux: qmp_recv_data, tmecom_decode
    fn receive<H: Barrier + ?Sized>(&mut self, h: &H, reply: &mut [u8]) -> Result<Option<usize>> {
        let base = self.input.offset as usize;
        let size = self.word(base);
        if size == 0 {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        let r = if size as usize <= REPLY || size > self.input.room() {
            Err(Fault::Reply(size).into())
        } else {
            let n = size as usize - REPLY;
            match reply.get_mut(..n) {
                Some(dst) => {
                    let at = base + 4 + REPLY;
                    self.memory.sync_for_cpu(at, n);
                    self.memory.read_bytes(at, dst);
                    Ok(Some(n))
                }
                None => Err(Invalid::Buffer.into()),
            }
        };
        h.fence(Fence::Full);
        self.set(base, 0);
        self.owed = false;
        r
    }
    async fn reach<H: Hal + ?Sized>(&mut self, h: &H, what: Wait, to: State) -> Result<()> {
        let mut wait = Paced::start(h, what, self.timeouts.setup);
        loop {
            if self.service(h)? == to {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(self.state as u8).await?;
        }
    }
    /// Bring up the link and open the channel. After a cancelled or failed
    /// attempt call it again: it goes on from where the engine is.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Down | State::Negotiating => self.reach(h, Wait::Link, State::Linked).await?,
            State::Closing => self.reach(h, Wait::Close, State::Linked).await?,
            _ => {}
        }
        if self.state == State::Linked {
            self.set(desc::LOCAL + desc::CHANNEL, UP);
            enter(h, &mut self.state, State::Opening);
            self.bell.notify(h);
        }
        self.reach(h, Wait::Open, State::Open).await
    }
    /// Send one request and copy the reply without its header. Returns its
    /// length. The bytes of both are up to the service that is asked.
    ///
    /// Replies carry nothing that names their request. So after an error, a
    /// timeout or a cancellation the channel is [`owed`](Self::owed) that
    /// reply. Call [`service`](Self::service) until it came, or close the
    /// channel.
    pub async fn request<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        request: &[u8],
        reply: &mut [u8],
    ) -> Result<usize> {
        // An empty buffer would mean a reply to be thrown away.
        if request.is_empty() || reply.is_empty() || request.len() > MAX {
            return Err(Invalid::Length.into());
        }
        self.service(h)?;
        if self.state != State::Open || self.owed {
            return Err(Invalid::State.into());
        }
        let size = (REQUEST + request.len()).next_multiple_of(4);
        if size > self.out.room() as usize {
            return Err(Invalid::Length.into());
        }
        let base = self.out.offset as usize;
        if self.word(base) != 0 {
            return Err(Invalid::State.into());
        }
        self.memory.zero(base + 4, size);
        self.memory.write_bytes(base + 4 + REQUEST, request);
        self.memory.sync_for_device(base + 4, size);
        h.fence(Fence::DmaWrite);
        self.owed = true;
        self.set(base, size as u32);
        self.bell.notify(h);

        let mut wait = Paced::start(h, Wait::Taken, self.timeouts.taken);
        let mut taken = false;
        loop {
            if let Some(n) = self.look(h, reply)? {
                // The engine wipes the length before it answers.
                wait.ready(());
                return Ok(n);
            }
            if self.state != State::Open {
                return Err(Fault::Closed.into());
            }
            if !taken && self.word(base) == 0 {
                taken = true;
                wait.ready(());
                wait = Paced::start(h, Wait::Reply, self.timeouts.reply);
                continue;
            }
            if let Err(e) = wait.not_yet_unread().await {
                if !taken {
                    // linux: qmp_notify_timeout
                    self.set(base, 0);
                }
                return Err(e.into());
            }
        }
    }
    /// Have the engine write its log to a physical address it may access.
    /// Returns the number of bytes. linux: tmelog_process_request
    pub async fn log<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        buffer: BusAddr,
        capacity: u32,
    ) -> Result<u32> {
        let end = buffer.0.checked_add(capacity.into());
        let at = u32::try_from(buffer.0).ok().filter(|a| *a != 0);
        let (Some(at), true) = (at, capacity != 0 && end.is_some_and(|e| e <= 1 << 32)) else {
            return Err(Invalid::Address.into());
        };
        let mut reply = [0; 12];
        let request = wire::log_request(at, capacity);
        let n = self.request(h, &request, &mut reply).await?;
        let [status, len, _] =
            [0, 4, 8].map(|i| u32::from_le_bytes([0, 1, 2, 3].map(|b| reply[i + b])));
        if n != reply.len() {
            return Err(Fault::Reply((n + REPLY) as u32).into());
        }
        if status != 0 {
            return Err(Fault::Status(status).into());
        }
        if len > capacity {
            return Err(Fault::Log(len).into());
        }
        Ok(len)
    }
    /// Close the channel and wait for the engine to agree. The link stays.
    /// It can be opened again with [`start`](Self::start).
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Down | State::Negotiating | State::Linked => return Ok(()),
            State::Closing => {}
            State::Opening | State::HalfOpen | State::Open => {
                self.set(desc::LOCAL + desc::CHANNEL, DOWN);
                enter(h, &mut self.state, State::Closing);
                self.bell.notify(h);
            }
        }
        self.reach(h, Wait::Close, State::Linked).await
    }
}
