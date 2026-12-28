//! Edge-local registration and bounded service waits.
//!
//! linux: context_alloc, fastrpc_invoke_send, fastrpc_rpmsg_callback,
//! poll_on_early_response, fastrpc_wait_for_completion and context_free.
use crate::{
    Buffers, Completion, Error, Event, Fault, Invalid, Lease, Operation, Phase, Protocol, Result,
    Ticket, Value, Wait,
    argument::{Location, Plan},
    error::{ARG, BUSY, MEMORY, SESSION, SLOT, SPACE, STATE, TICKET, command, transport},
    job::Job,
    request::Origin,
};
use fastrpc::{
    COUNTERS, CRCS, Domain, EXTENDED, Incoming, MAX_SEQUENCE, Reply, SIGNALS, Signal, signal,
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use ipc::Packet;
pub mod pdr;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Registration validated, no transport bound.
    Attached,
    /// Contexts can be queued and dispatched.
    Running,
    /// Transport or DMA ownership uncertain.
    Failed,
    /// All resources reclaimed.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// FastRPC wait budgets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Outbound packet acceptance.
    pub send: Bound,
    /// Overall wait after publication.
    pub reply: Bound,
    /// Initial rapid shared marker polling window.
    pub poll: Bound,
}

impl Timeouts {
    /// Downstream RPC_TIMEOUT and FASTRPC_POLL_TIME. The host imposes an
    /// explicit deadline on user jobs as well as kernel service messages.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(5000), us(50)),
        reply: Bound::new(ms(5000), us(50)),
        poll: Bound::new(us(4000), us(1)),
    };
}
/// Per-channel protocol and scheduler settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Peer metadata and context profile.
    pub protocol: Protocol,
    /// First wire context index assigned to this pool.
    pub first_slot: u16,
    /// Maximum outstanding jobs per session.
    pub pending: u16,
    /// Enable mainline polling for eligible dynamic user handles.
    pub polling: bool,
    /// Wait budgets.
    pub timeouts: Timeouts,
}

impl Config {
    /// Downstream Linux control defaults. Leave the first 70 context
    /// numbers available to the system. Reserve private control slots
    /// separately if the platform requires them.
    pub const LINUX: Self = Self {
        protocol: Protocol::Downstream,
        first_slot: 70,
        pending: 64,
        polling: false,
        timeouts: Timeouts::LINUX,
    };
    /// The dsp-kernel module of the SM8850. Use [`Space::Wide`](crate::Space::Wide) there.
    pub const SM8850: Self = Self {
        protocol: Protocol::Modern,
        ..Self::LINUX
    };
    /// Mainline 8-bit context profile. Enable polling explicitly only
    /// when the remote firmware advertises support.
    pub const MAINLINE: Self = Self {
        protocol: Protocol::Mainline,
        first_slot: 1,
        timeouts: Timeouts {
            poll: Bound::new(us(10_000), us(1)),
            ..Timeouts::LINUX
        },
        ..Self::LINUX
    };
}
/// Serialized channel owner. The endpoint can be borrowed separately
/// for each service step, provided it remains bound to the same peer.
#[must_use]
pub struct Controller<'a, 'r, D> {
    pool: Buffers<'a, 'r, D>,
    config: Config,
    state: State,
    sequence: u64,
    boot: ipc::Binding,
    monitors: [pdr::Monitor; 3],
}
impl<'a, 'r, D: DmaBuffer> Controller<'a, 'r, D> {
    /// Check session credentials, storage and all DMA ranges without
    /// publishing or reading device memory.
    pub fn new(pool: Buffers<'a, 'r, D>, config: Config) -> Result<Self> {
        pool.validate(config)?;
        if config.polling && config.protocol != Protocol::Mainline {
            return Err(Error::Unsupported(crate::Unsupported::Protocol));
        }
        Ok(Self {
            pool,
            config,
            state: State::Attached,
            sequence: 0,
            boot: ipc::Binding::new(),
            monitors: [pdr::Monitor::EMPTY; 3],
        })
    }
    /// Current edge lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Make the client available after transport discovery and mapping.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Last confirmed process domain.
    pub fn domain(&self, session: usize) -> Result<Option<Domain>> {
        self.pool
            .sessions
            .get(session)
            .map(crate::Session::domain)
            .ok_or(SESSION)
    }
    /// Mapping, active job claim and retained DMA handle status.
    pub fn region(&self, index: usize) -> Result<(Lease, bool, bool)> {
        self.pool
            .regions
            .get(index)
            .map(|r| (r.lease(), r.claimed(), r.retained()))
            .ok_or(MEMORY)
    }
    /// Lend an idle descriptor's storage for initialization. Unlike
    /// [Self::descriptor], this requires a free registration with no
    /// outstanding job or remote ownership. The view cannot replace
    /// the backing allocation. Complete CPU writes before mapping it.
    pub fn idle_descriptor(
        &mut self,
        session: usize,
        index: usize,
        fd: i32,
    ) -> Result<hw::dma::View<'_, D>> {
        self.running()?;
        let r = self.pool.regions.get_mut(index).ok_or(MEMORY)?;
        if r.owner != session {
            return Err(crate::error::AUTHORITY);
        }
        if r.fd != Some(fd) {
            return Err(crate::error::FD);
        }
        if !r.available() {
            return Err(BUSY);
        }
        let data = r.dma_mut()?;
        let len = data.len();
        hw::dma::View::new(data, 0, len).ok_or(MEMORY)
    }
    /// Lend a read-only, zero-offset descriptor mapping to a shared
    /// memory consumer such as a sensor direct-report reader. The live
    /// borrow excludes submission, unmapping and reset. A claimed region,
    /// retained handle or other mapping type cannot be borrowed. Use the
    /// client's publication protocol and DMA barriers while reading.
    pub fn descriptor(&self, session: usize, index: usize, fd: i32) -> Result<&D> {
        self.running()?;
        let r = self.pool.regions.get(index).ok_or(MEMORY)?;
        if r.owner != session {
            return Err(crate::error::AUTHORITY);
        }
        self.available(session)?;
        if !matches!(r.lease(),Lease::Mapped{mapping:crate::Mapping::Memory{fd:actual,offset:0,..},..} if fd==actual)
            || r.fd != Some(fd)
        {
            return Err(crate::error::FD);
        }
        let data = r.dma()?;
        r.window(0, data.len())?;
        Ok(data)
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn fail(&mut self, h: &(impl Diag + ?Sized), error: Error) -> Error {
        enter(h, &mut self.state, State::Failed);
        error
    }
    /// Revoke all service and process access after out-of-band link loss.
    /// Keeps jobs, process identities and allocations pinned until
    /// [Self::after_reset] following confirmed DMA quiescence.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state == State::Running {
            enter(h, &mut self.state, State::Failed);
        }
    }
    fn verify(&mut self, h: &(impl Diag + ?Sized), generation: Option<u64>) -> Result<()> {
        self.running()?;
        if self.boot.bind(generation) {
            Ok(())
        } else {
            Err(self.fail(h, Error::Gone))
        }
    }
    fn job(&self, ticket: Ticket) -> Result<&Job> {
        self.running()?;
        self.pool
            .slots
            .get(ticket.index)
            .and_then(|s| s.job.as_ref())
            .filter(|j| j.ticket == ticket)
            .ok_or(TICKET)
    }
    /// Observe an occupied slot without consuming its completion.
    pub fn slot(&self, index: usize) -> Result<Option<(Ticket, Phase)>> {
        self.pool
            .slots
            .get(index)
            .map(crate::Slot::state)
            .ok_or(SLOT)
    }
    /// Observe a job by its original ticket.
    pub fn phase(&self, ticket: Ticket) -> Result<Phase> {
        Ok(self.job(ticket)?.phase)
    }
    /// Last remote wake estimate in microseconds.
    pub fn early_wake(&self, ticket: Ticket) -> Result<Option<u32>> {
        Ok(self.job(ticket)?.wake)
    }
    /// Inspect a retained completion. None means the job is still active.
    pub fn completion(&self, ticket: Ticket) -> Result<Option<Completion>> {
        Ok(self.job(ticket)?.complete)
    }
    fn can_queue(&self, id: usize, control: bool) -> Result<()> {
        let mut pending = 0usize;
        for slot in self.pool.slots.iter().filter(|slot| slot.owner == id) {
            if let Some(job) = slot.job.as_ref() {
                if control || job.work.control() {
                    return Err(BUSY);
                }
                pending += 1;
            }
        }
        if pending >= usize::from(self.config.pending) {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Prepare a complete request and acquire its private slot and region
    /// claims. This copies input slices before returning. Lifecycle and map
    /// operations require all jobs in that session to have been retired.
    #[inline]
    pub fn begin(&mut self, index: usize, thread: u32, operation: Operation<'_>) -> Result<Ticket> {
        self.running()?;
        let slot = self.pool.slots.get(index).ok_or(SLOT)?;
        if slot.job.is_some() {
            return Err(BUSY);
        }
        if thread & fastrpc::SESSION != 0 {
            return Err(SESSION);
        }
        let owner = slot.owner;
        self.check_operation(owner, operation)?;
        let session = &self.pool.sessions[owner];
        let protocol = self.config.protocol;
        let origin = Origin {
            protocol,
            id: owner,
            session,
            regions: self.pool.regions,
        };
        let prepared = origin.prepare(operation)?;
        self.can_queue(owner, prepared.work.control())?;
        let sequence = self
            .sequence
            .checked_add(1)
            .filter(|n| *n <= MAX_SEQUENCE)
            .ok_or(Error::Invalid(Invalid::Sequence))?;
        let wire_index = u16::try_from(index)
            .ok()
            .and_then(|idx| idx.checked_add(self.config.first_slot))
            .ok_or(SLOT)?;
        let context = fastrpc::Context::new(
            protocol,
            sequence,
            wire_index,
            prepared.domain,
            prepared.asynchronous,
        )
        .map_err(command)?;
        let ticket = Ticket { index, context };
        let polling =
            self.config.polling && prepared.handle > 20 && prepared.domain == Domain::User;
        let thread = if session.identity.secondary {
            thread | fastrpc::SESSION
        } else {
            thread
        };
        let plan = Plan {
            protocol,
            session,
            thread,
            regions: self.pool.regions,
            ticket,
            polling,
        };
        let slot = &mut self.pool.slots[index];
        let job = slot.prepare(&plan, &prepared)?;
        slot.claim(self.pool.regions, job);
        self.sequence = sequence;
        Ok(ticket)
    }
    /// Cancel only before publication. No remote resources are released.
    pub fn cancel(&mut self, ticket: Ticket) -> Result<()> {
        if self.phase(ticket)? != Phase::Queued {
            return Err(STATE);
        }
        self.pool.release_claims(ticket);
        self.pool.slots[ticket.index].clear();
        Ok(())
    }
    /// Publish once. A false result indicates backpressure without
    /// ownership transfer. An uncertain transport error pins the pool.
    #[inline]
    pub fn try_send(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Barrier + Diag + ?Sized),
        ticket: Ticket,
    ) -> Result<bool> {
        self.verify(h, p.generation())?;
        let job = self.job(ticket)?;
        if job.phase != Phase::Queued {
            return Err(STATE);
        }
        self.available(self.pool.slots[ticket.index].owner)?;
        self.pool.slots[ticket.index].publish(h, self.pool.regions, job);
        let bytes = job.message.bytes();
        match p.try_send(&bytes) {
            Ok(false) => {
                self.pool.slots[ticket.index].withdraw(h, self.pool.regions, job);
                Ok(false)
            }
            Ok(true) => {
                self.pool.slots[ticket.index].published(self.pool.regions)?;
                Ok(true)
            }
            Err(e) => Err(self.fail(h, transport(e))),
        }
    }
    /// Raise a signal on the DSP side of a user process. A false result
    /// indicates backpressure. linux: fastrpc_dspsignal_signal
    pub fn try_signal(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Barrier + Diag + ?Sized),
        session: usize,
        number: u32,
    ) -> Result<bool> {
        self.verify(h, p.generation())?;
        if self.config.protocol != Protocol::Modern {
            return Err(Error::Unsupported(crate::Unsupported::Protocol));
        }
        let owner = self.pool.sessions.get(session).ok_or(SESSION)?;
        self.available(session)?;
        if owner.domain != Some(Domain::User) || number >= SIGNALS {
            return Err(Invalid::Argument.into());
        }
        // Whatever the application wrote before has to be visible.
        h.fence(Fence::DmaWrite);
        p.try_send(&signal(owner.identity.client, number))
            .map_err(|e| self.fail(h, transport(e)))
    }
    fn response(&mut self, h: &(impl Barrier + ?Sized), reply: Reply) -> Result<Event> {
        if reply.notification() {
            return Ok(Event::Notification(reply.status));
        }
        let ctx = reply.context;
        let slot = ctx
            .slot(self.config.protocol)
            .checked_sub(self.config.first_slot)
            .map(usize::from);
        let Some(index) = slot.filter(|&i| {
            self.pool.slots.get(i).is_some_and(|s| {
                s.expected(ctx)
                    .is_some_and(|j| !self.blocked(s.owner, j.message.client))
            })
        }) else {
            return Ok(Event::Stale(ctx));
        };
        let job = self.pool.slots[index].job.as_mut().ok_or(STATE)?;
        let ticket = job.ticket;
        match reply.signal {
            Some(Signal::Wake) => {
                job.wake = Some(reply.early_us);
                Ok(Event::Wake(ticket, reply.early_us))
            }
            Some(Signal::Early) => {
                job.phase = Phase::Early;
                job.early = reply.status;
                job.poll = true;
                Ok(Event::Early(ticket))
            }
            Some(Signal::Normal | Signal::Complete) | None => self
                .pool
                .complete(h, ticket, reply.status)
                .map(Event::Complete),
        }
    }
    fn dispatch(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Barrier + ?Sized),
    ) -> Result<Event> {
        // Check eligible slots before reading one packet. Each observed marker
        // consumes its job exactly once and late final packets become stale.
        for slot in self.pool.slots.iter() {
            if let Some(job) = slot.job.as_ref().filter(|j| j.waiting() && j.poll)
                && !self.blocked(slot.owner, job.message.client)
                && slot.marker(h, job.layout.poll()) == self.config.protocol.poll_word()
            {
                let (ticket, status) = (job.ticket, job.early);
                return self.pool.complete(h, ticket, status).map(Event::Complete);
            }
        }
        let mut rx = [0; EXTENDED];
        let Some(n) = p.try_recv(&mut rx).map_err(transport)? else {
            return Ok(Event::Idle);
        };
        let bytes = rx.get(..n).ok_or(Error::Device(Fault::Length))?;
        match Incoming::parse(self.config.protocol, bytes) {
            Ok(Incoming::Reply(reply)) => self.response(h, reply),
            Ok(Incoming::Status { client, state }) => Ok(Event::Process(client, state)),
            Ok(Incoming::Signal { client, number }) => Ok(Event::Signal(client, number)),
            Err(e) => Err(Error::Device(Fault::Wire(e))),
        }
    }
    /// Check eligible poll words and consume at most one completion or
    /// packet. The host may dispatch jobs in any completion order.
    #[inline]
    pub fn poll(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<Event> {
        self.verify(h, p.generation())?;
        self.dispatch(p, h).map_err(|e| self.fail(h, e))
    }
    /// Bounded publication and wait. The ticket survives timeout or
    /// cancellation. Other completions remain retrievable by ticket.
    pub async fn wait(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Hal + ?Sized),
        ticket: Ticket,
    ) -> Result<Completion> {
        self.wait_with(p, h, ticket, |_| {}).await
    }
    /// As [`Self::wait`], delivering dispatcher events, including
    /// notifications and other clients' replies, to a common callback.
    pub async fn wait_with(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Hal + ?Sized),
        ticket: Ticket,
        mut event: impl FnMut(Event),
    ) -> Result<Completion> {
        self.verify(h, p.generation())?;
        let timeouts = self.config.timeouts;
        let job = self.job(ticket)?;
        if job.waiting() && self.blocked(self.pool.slots[ticket.index].owner, job.message.client) {
            return Err(Invalid::Offline.into());
        }
        if job.phase == Phase::Queued {
            let mut send = Paced::start(h, Wait::Send, timeouts.send);
            while !self.try_send(p, h, ticket)? {
                event(self.poll(p, h)?);
                send.not_yet(ticket.context.raw()).await?;
            }
            send.ready(());
        }
        let mut response = Paced::start(h, Wait::Reply, timeouts.reply);
        let mut fast = None;
        loop {
            if let Some(c) = self.completion(ticket)? {
                return response.ready(Ok(c));
            }
            event(self.poll(p, h)?);
            let job = self.job(ticket)?;
            if let Some(c) = job.complete {
                return response.ready(Ok(c));
            }
            let interval = if job.poll
                && h.now()
                    < *fast.get_or_insert_with(|| h.now().saturating_add(timeouts.poll.limit))
            {
                timeouts.poll.poll
            } else {
                timeouts.reply.poll
            };
            response.not_yet_in(interval, ticket.context.raw()).await?;
        }
    }
    fn done(&self, ticket: Ticket) -> Result<&Job> {
        let job = self.job(ticket)?;
        job.complete.ok_or(STATE)?.result()?;
        Ok(job)
    }
    /// Copy a completed ordinary output using only the original host
    /// offset and length. The index starts at the first output buffer.
    #[inline]
    pub fn output(&self, ticket: Ticket, index: usize, dst: &mut [u8]) -> Result<usize> {
        let job = self.done(ticket)?;
        let slot = &self.pool.slots[ticket.index];
        let record = slot.output(job.layout.scalars(), index)?;
        let n = record.size();
        let dst = dst.get_mut(..n).ok_or(SPACE)?;
        match record.location {
            Location::Empty => (),
            Location::Inline(offset) => slot.data.read_bytes(offset, dst),
            Location::Shared(i, offset) => {
                let region = &self.pool.regions[i];
                if region.retained {
                    return Err(BUSY);
                }
                region.dma()?.read_bytes(offset, dst);
            }
        }
        Ok(n)
    }
    /// Read an individual capability, numbering from one.
    pub fn capability(&self, ticket: Ticket, id: u16) -> Result<u32> {
        let job = self.done(ticket)?;
        let Some(Value::Capabilities(n)) = job.complete.and_then(|c| c.value) else {
            return Err(STATE);
        };
        if id == 0 || id > n {
            return Err(ARG);
        }
        let slot = &self.pool.slots[ticket.index];
        let offset = slot.inline(job.layout.scalars(), usize::from(n) * 4)?;
        Ok(slot.data.read_u32_le(offset + usize::from(id - 1) * 4))
    }
    /// Optional DSP CRC for the original argument index.
    pub fn crc(&self, ticket: Ticket, index: usize) -> Result<u32> {
        let job = self.done(ticket)?;
        if index >= CRCS || index >= job.layout.scalars().count() {
            return Err(ARG);
        }
        Ok(self.pool.slots[ticket.index]
            .data
            .read_u32_le(job.layout.crcs() + index * 4))
    }
    /// Downstream DSP-supplied performance field. The wire array can
    /// begin at an unaligned address.
    pub fn counter(&self, ticket: Ticket, index: usize) -> Result<u64> {
        let job = self.done(ticket)?;
        let at = job.layout.counters().ok_or(STATE)?;
        if index >= COUNTERS {
            return Err(ARG);
        }
        Ok(self.pool.slots[ticket.index]
            .data
            .read_u64_le(at + index * 8))
    }
    /// Retire a completed job and its argument claims. Persistent maps
    /// and outstanding DMA handles are tracked independently.
    pub fn retire(&mut self, ticket: Ticket) -> Result<Completion> {
        let completion = self.completion(ticket)?.ok_or(STATE)?;
        self.pool.release_claims(ticket);
        self.pool.slots[ticket.index].clear();
        Ok(completion)
    }
    /// Publish bytes into an idle region. For a live mapping, the host
    /// must have synchronized access with the remote application.
    #[inline]
    pub fn write(
        &mut self,
        h: &(impl Barrier + ?Sized),
        index: usize,
        offset: usize,
        bytes: &[u8],
    ) -> Result<()> {
        self.running()?;
        self.check_region(index)?;
        self.pool
            .regions
            .get_mut(index)
            .ok_or(MEMORY)?
            .write(h, offset, bytes)
    }
    /// Acquire bytes from an idle region. For a live mapping, synchronize
    /// remote producer activity before calling.
    #[inline]
    pub fn read(
        &self,
        h: &(impl Barrier + ?Sized),
        index: usize,
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        self.running()?;
        self.check_region(index)?;
        self.pool
            .regions
            .get(index)
            .ok_or(MEMORY)?
            .read(h, offset, dst)
    }
    /// Stop an empty channel after process release.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.pool.sessions.iter().any(|s| s.domain.is_some())
            || self.pool.slots.iter().any(|s| s.job.is_some())
            || self.pool.regions.iter().any(|r| !r.available())
        {
            return Err(BUSY);
        }
        self.monitors.fill(pdr::Monitor::EMPTY);
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// **Only after confirmed peer reset and DMA quiescence**, invalidate
    /// all contexts, acquire memory and return to stopped state. Drain old
    /// transport packets and reestablish grants before restarting.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        for s in self.pool.slots.iter_mut() {
            s.release();
        }
        for r in self.pool.regions.iter_mut() {
            r.reset();
        }
        h.fence(Fence::DmaRead);
        for session in self.pool.sessions.iter_mut() {
            session.domain = None;
        }
        self.monitors.fill(pdr::Monitor::EMPTY);
        self.boot.reset();
        enter(h, &mut self.state, State::Stopped);
    }
    /// Recover the full registration pool while stopped or before startup.
    // Failed recovery returns the complete owner, including its DMA loans.
    #[allow(clippy::result_large_err)]
    pub fn into_buffers(self) -> core::result::Result<Buffers<'a, 'r, D>, Self> {
        if matches!(self.state, State::Attached | State::Stopped) {
            Ok(self.pool)
        } else {
            Err(self)
        }
    }
}
