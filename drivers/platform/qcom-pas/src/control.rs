//! PIL load and processor lifecycle.
use crate::{
    Buffers, Config, Error, Fault, Handover, Invalid, Ports, Power, Result, Setup, Sideband,
    Signals, Vote, Wait,
    error::{self, STATE},
};
use hw::{Diag, DmaBuffer, Hal, Instant, lifecycle::enter, wait::Paced};
use mdt::{Metadata, Plan};
use scm::{
    Reply, Request, Scm,
    memory::{self, Grant, HLOS, RW, RWX, Region},
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Memory assigned to the host.
    Attached,
    /// Proxy votes, PAS initialization or payload transfer.
    Loading,
    /// Authenticated and waiting for readiness.
    Starting,
    /// Ready for clients.
    Running,
    /// Remote fatal or watchdog interrupt.
    Crashed,
    /// Force-stop, secure shutdown or vote release.
    Stopping,
    /// Host owns all memory and votes are released.
    Stopped,
    /// Retry shutdown after resolving transport faults.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Loading => Handoff,
        Starting => Configured,
        Running => Running,
        Crashed => Failed,
        Stopping => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Potentially accepted secure operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Metadata publication.
    Initialize,
    /// Memory window configuration.
    Setup,
    /// Shared staging grant.
    Share,
    /// Transfer ownership to the subsystem.
    Grant,
    /// Authenticate and release reset.
    Start,
    /// Secure processor shutdown.
    Shutdown,
    /// Return the image to the host.
    Reclaim,
}

/// Shutdown request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Attempt a force-stop handshake before secure shutdown.
    Graceful,
    /// Skip the handshake, including crash recovery.
    Immediate,
}

/// Orderly shutdown outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Secure shutdown without a requested handshake.
    Stopped,
    /// Remote acknowledged the stop request.
    Acknowledged,
    /// No acknowledgment by the deadline, secure shutdown succeeded.
    TimedOut,
    /// The remote reported a crash during the handshake.
    Crashed,
}

const HOST: u64 = 1 << HLOS;
/// Owns all memory the secure monitor or remote processor may access.
/// A fault or cancelled future never authorizes buffer reuse by itself.
#[must_use]
pub struct Controller<'a, D> {
    memory: Buffers<'a, D>,
    cfg: Config,
    state: State,
    region: Region,
    record: Option<crate::imem::Record>,
    owners: u64,
    uncertain: Option<Operation>,
    latched: Signals,
    deadline: Option<Instant>,
    voted: u8,
    confirmed: u8,
    initialized: bool,
    force: bool,
    pinged: bool,
}

impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Validate the memory windows and ownership profile without I/O.
    pub fn new(memory: Buffers<'a, D>, cfg: Config) -> Result<Self> {
        memory.valid(cfg.vm)?;
        Ok(Self {
            memory,
            cfg,
            state: State::Attached,
            region: Region { base: 0, size: 0 },
            record: None,
            owners: HOST,
            uncertain: None,
            latched: Signals::NONE,
            deadline: None,
            voted: 0,
            confirmed: 0,
            initialized: false,
            force: false,
            pinged: false,
        })
    }
    /// Lifecycle, including partially completed boot and shutdown.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last confirmed hypervisor ownership mask. This does not imply that
    /// firmware has released a protected image.
    pub const fn owners(&self) -> u64 {
        self.owners
    }
    /// A potentially accepted SCM request awaiting a confirmed disposition.
    pub const fn uncertain(&self) -> Option<Operation> {
        self.uncertain
    }
    /// All processor edges latched during this boot generation.
    pub const fn signals(&self) -> Signals {
        self.latched
    }
    /// Next maintenance deadline for timed handover.
    pub const fn proxy_deadline(&self) -> Option<Instant> {
        self.deadline
    }
    /// Active, partially applied or incompletely released vote.
    pub const fn voted(&self, v: Vote) -> bool {
        self.voted & v.bit() != 0
    }
    /// Last validated primary image range, excluding any extra PAS tail.
    pub const fn region(&self) -> Option<Region> {
        if self.region.size > 0 {
            Some(self.region)
        } else {
            None
        }
    }
    pub(crate) fn idle(&self) -> bool {
        matches!(self.state, State::Attached | State::Stopped)
    }
    /// Recover the supplied physical memory after confirmed shutdown.
    #[allow(clippy::result_large_err)]
    pub fn into_buffers(self) -> core::result::Result<Buffers<'a, D>, Self> {
        if self.idle() && self.record.is_none() {
            Ok(self.memory)
        } else {
            Err(self)
        }
    }
    /// Retained PIL slot, including interrupted publication or removal.
    pub const fn record(&self) -> Option<crate::imem::Record> {
        self.record
    }
    /// Validate the complete image and reserve an IMEM slot before boot.
    /// Supply the same plan to [`Self::boot`]. If the table write fails,
    /// use [`Self::clear_record`] to withdraw any partial publication.
    pub fn publish_record<M: hw::Mmio>(
        &mut self,
        h: &(impl hw::Barrier + ?Sized),
        table: &mut crate::imem::Table<M>,
        name: crate::imem::Name,
        plan: Plan<'_, '_>,
    ) -> Result<()> {
        if !self.idle() || self.record.is_some() {
            return Err(STATE);
        }
        let (region, _) = self.memory.validate(plan, self.cfg)?;
        let record = table.reserve(name, region)?;
        self.region = region;
        table.publish(h, self.record.insert(record))
    }
    /// After secure shutdown and VM release, clear the image range while
    /// retaining the name for the next boot. Retry with the same table on
    /// an IMEM error. Buffer recovery is blocked until this succeeds.
    pub fn clear_record<M: hw::Mmio>(
        &mut self,
        h: &(impl hw::Barrier + ?Sized),
        table: &mut crate::imem::Table<M>,
    ) -> Result<()> {
        if !self.idle() {
            return Err(STATE);
        }
        if let Some(r) = self.record.as_mut() {
            table.clear(h, r, self.region)?;
            self.record = None;
        }
        Ok(())
    }
    /// Probe the configured PAS identifier on a running transport.
    pub async fn supported<S: Scm + ?Sized, H: Hal + ?Sized>(
        &self,
        secure: &mut S,
        h: &H,
    ) -> Result<bool> {
        if !self.idle() {
            return Err(STATE);
        }
        let reply = secure
            .call(h, &self.cfg.pas.supported())
            .await
            .map_err(|e| error::transport(e, Fault::Transport))?;
        Ok(reply.0[0] != 0)
    }
    /// Preflight image metadata, physical placement and assignment bounds.
    /// No clock, memory or monitor side effect occurs here.
    pub fn check(&self, plan: Plan<'_, '_>) -> Result<Region> {
        self.memory.validate(plan, self.cfg).map(|v| v.0)
    }
    fn commit(&mut self, op: Operation) {
        let remote = self.cfg.vm.map_or(0, |id| 1u64 << id);
        match op {
            Operation::Initialize => self.initialized = true,
            Operation::Shutdown => self.initialized = false,
            Operation::Share => self.owners = HOST | remote,
            Operation::Grant => self.owners = remote,
            Operation::Reclaim => self.owners = HOST,
            Operation::Setup | Operation::Start => {}
        }
    }
    /// Resolve an interrupted monitor request after resuming the transport.
    /// Supply its final reply, or None only when the transport confirms the
    /// call was never accepted. This only permits shutdown and recovery.
    pub fn resolve(&mut self, reply: Option<Reply>) -> Result<()> {
        let op = self.uncertain.take().ok_or(STATE)?;
        if reply.is_some_and(|r| r.0[0] == 0) {
            self.commit(op);
        }
        Ok(())
    }
    pub(crate) async fn vote<P: Power + ?Sized, H: Hal + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        vote: Vote,
        on: bool,
    ) -> Result<()> {
        let bit = vote.bit();
        if (on && self.confirmed & bit != 0) || (!on && !self.voted(vote)) {
            return Ok(());
        }
        self.voted |= bit;
        self.confirmed &= !bit;
        p.vote(h, vote, on).await.map_err(error::power)?;
        if on {
            self.confirmed |= bit;
        } else {
            self.voted &= !bit;
            if vote == Vote::Proxy {
                self.deadline = None;
            }
        }
        Ok(())
    }
    async fn call<S: Scm + ?Sized, H: Hal + ?Sized>(
        &mut self,
        s: &mut S,
        h: &H,
        op: Operation,
        request: Request,
    ) -> Result<()> {
        match s.call(h, &request).await {
            Ok(r) if r.0[0] == 0 => {
                self.commit(op);
                Ok(())
            }
            Ok(r) => Err(Error::Device(Fault::Service(r.0[0]))),
            Err(e) => {
                self.uncertain = Some(op);
                Err(error::transport(e, Fault::Transport))
            }
        }
    }
    async fn assign<S: Scm + ?Sized, H: Hal + ?Sized>(
        &mut self,
        s: &mut S,
        h: &H,
        op: Operation,
    ) -> Result<()> {
        let Some(vmid) = self.cfg.vm else {
            return Ok(());
        };
        let d = self.memory.assignment.as_mut().ok_or(error::SCRATCH)?;
        let shared = [
            Grant {
                vmid: HLOS,
                permissions: RW,
            },
            Grant {
                vmid,
                permissions: RW,
            },
        ];
        let reclaim = [Grant {
            vmid: HLOS,
            permissions: RWX,
        }];
        let grants = match op {
            Operation::Share => &shared[..],
            Operation::Grant => &shared[1..],
            Operation::Reclaim => &reclaim[..],
            _ => return Err(STATE),
        };
        match memory::assign(s, h, d, &[self.region], &mut self.owners, grants).await {
            Ok(()) => Ok(()),
            Err(scm::Error::Device(scm::Fault::Service(code))) => {
                Err(Error::Device(Fault::Service(code)))
            }
            Err(scm::Error::Invalid(_)) => Err(error::SCRATCH),
            Err(e) => {
                self.uncertain = Some(op);
                Err(error::transport(e, Fault::Transport))
            }
        }
    }
    async fn observe<L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<Signals> {
        let edges = link.take(h).await.map_err(error::signals)?;
        self.latched |= edges;
        if self.latched.contains(Signals::FATAL) {
            return Err(Error::Device(Fault::Fatal));
        }
        if self.latched.contains(Signals::WATCHDOG) {
            return Err(Error::Device(Fault::Watchdog));
        }
        Ok(edges)
    }
    async fn handover<P: Power + ?Sized, H: Hal + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if self.latched.contains(Signals::HANDOVER)
            || self.deadline.is_some_and(|end| h.now() >= end)
        {
            self.vote(p, h, Vote::Proxy, false).await?;
        }
        Ok(())
    }
    async fn ready<P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        p: &mut P,
        link: &mut L,
        h: &H,
    ) -> Result<()> {
        if self.cfg.handover == Handover::Timeout {
            self.deadline = Some(h.now().saturating_add(self.cfg.timeouts.proxy));
        }
        if self.cfg.ready {
            let mut wait = Paced::start(h, Wait::Ready, self.cfg.timeouts.ready);
            loop {
                self.observe(link, h).await?;
                self.handover(p, h).await?;
                if self.latched.contains(Signals::READY) {
                    wait.ready(());
                    break;
                }
                wait.not_yet(self.latched.0).await?;
            }
        }
        if self.cfg.handover == Handover::Ready {
            self.vote(p, h, Vote::Proxy, false).await?;
        }
        Ok(())
    }
    async fn launch<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        plan: Plan<'_, '_>,
        metadata: Metadata<'_>,
    ) -> Result<()> {
        let pas = self.cfg.pas;
        self.vote(ports.power, h, Vote::Proxy, true).await?;
        self.vote(ports.power, h, Vote::Secure, true).await?;
        self.memory.publish(h, metadata);
        self.call(
            ports.secure,
            h,
            Operation::Initialize,
            pas.init(self.memory.metadata.bus_addr()),
        )
        .await?;
        if self.cfg.setup == Setup::Always || plan.layout().relocatable() {
            let memory = pas.memory(
                hw::BusAddr(self.region.base),
                self.region.size + self.cfg.tail,
            );
            self.call(ports.secure, h, Operation::Setup, memory).await?;
        }
        self.assign(ports.secure, h, Operation::Share).await?;
        self.vote(ports.power, h, Vote::Secure, false).await?;
        self.memory.load(h, plan)?;
        self.vote(ports.power, h, Vote::Secure, true).await?;
        self.assign(ports.secure, h, Operation::Grant).await?;
        self.vote(ports.power, h, Vote::Active, true).await?;
        self.call(ports.secure, h, Operation::Start, pas.start())
            .await?;
        enter(h, &mut self.state, State::Starting);
        self.vote(ports.power, h, Vote::Secure, false).await?;
        self.ready(ports.power, ports.sideband, h).await
    }
    /// Validate the complete plan, vote startup resources, initialize PAS,
    /// grant staging memory, copy and zero the segments, transfer ownership,
    /// then authenticate and start. On a known failure attempt shutdown
    /// before returning. Transport uncertainty retains the complete session.
    pub async fn boot<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        plan: Plan<'_, '_>,
    ) -> Result<()> {
        if !self.idle() {
            return Err(STATE);
        }
        let r = self.attempt(ports, h, plan).await;
        if r.is_err()
            && !self.idle()
            && self.uncertain.is_none()
            && let Err(cleanup) = self.release(ports, h).await
        {
            enter(h, &mut self.state, State::Failed);
            return Err(if cleanup == Error::Gone {
                cleanup
            } else {
                Error::Device(Fault::Cleanup(cleanup.kind()))
            });
        }
        r
    }
    /// Boot without cleaning up after a failure.
    pub(crate) async fn attempt<
        S: Scm + ?Sized,
        P: Power + ?Sized,
        L: Sideband + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        plan: Plan<'_, '_>,
    ) -> Result<()> {
        if !self.idle() {
            return Err(STATE);
        }
        let (region, md) = self.memory.validate(plan, self.cfg)?;
        if self
            .record
            .is_some_and(|r| !r.published() || self.region != region)
        {
            return Err(STATE);
        }
        self.region = region;
        self.latched = Signals::NONE;
        enter(h, &mut self.state, State::Loading);
        match self.launch(ports, h, plan, md).await {
            Ok(()) => {
                enter(h, &mut self.state, State::Running);
                Ok(())
            }
            Err(error) => {
                self.fail(h, error);
                Err(error)
            }
        }
    }
    /// Take over an image that the bootloader started in memory this
    /// controller holds. Waits for readiness, then for an answer to a ping
    /// if the configuration asks for one. Signals the processor raised
    /// before must be delivered as edges, see
    /// `qcom_smp2p::Controller::retrigger`. Votes stay with the processor.
    /// After a failure use [`Controller::shutdown`], then boot normally.
    /// linux: adsp_attach, read_early_boot_register, ping_subsystem
    pub async fn attach<S: ?Sized, P: ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        self.adopt(h)?;
        enter(h, &mut self.state, State::Starting);
        let r = self.greet(ports.sideband, h).await;
        match r {
            Ok(()) => enter(h, &mut self.state, State::Running),
            Err(e) => self.fail(h, e),
        }
        r
    }
    /// Count an image as started. Who owns its memory is only known if
    /// no VM was meant to have it.
    pub(crate) fn adopt<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Attached || self.cfg.vm.is_some() || self.record.is_some() {
            return Err(STATE);
        }
        self.initialized = true;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn greet<L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<()> {
        if self.cfg.ready {
            self.expect(
                link,
                h,
                Signals::READY,
                Wait::Ready,
                self.cfg.timeouts.ready,
            )
            .await?;
        }
        let Some(bound) = self.cfg.pong else {
            return Ok(());
        };
        self.latched = self.latched.without(Signals::PONG);
        self.pinged = true;
        link.ping(h, true)
            .ok_or(Error::Unsupported(crate::Unsupported::Ping))?
            .map_err(error::signals)?;
        let r = self.expect(link, h, Signals::PONG, Wait::Pong, bound).await;
        self.hush(link, h)?;
        r
    }
    async fn expect<L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        signal: Signals,
        what: Wait,
        bound: hw::Bound,
    ) -> Result<()> {
        let mut wait = Paced::start(h, what, bound);
        loop {
            self.observe(link, h).await?;
            if self.latched.contains(signal) {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(self.latched.0).await?;
        }
    }
    fn hush<L: Sideband + ?Sized, H: Hal + ?Sized>(&mut self, link: &mut L, h: &H) -> Result<()> {
        if self.pinged {
            if let Some(r) = link.ping(h, false) {
                r.map_err(error::signals)?;
            }
            self.pinged = false;
        }
        Ok(())
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) {
        let state = if matches!(error, Error::Device(Fault::Fatal | Fault::Watchdog)) {
            State::Crashed
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
    }
    /// Service latched processor interrupts and any expired proxy vote.
    /// A crash blocks further dispatch and requires secure shutdown.
    pub async fn poll<S: ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<Signals> {
        if self.state != State::Running {
            return Err(STATE);
        }
        let edges = match self.observe(ports.sideband, h).await {
            Ok(v) => v,
            Err(e) => {
                self.fail(h, e);
                return Err(e);
            }
        };
        if let Err(e) = self.handover(ports.power, h).await {
            self.fail(h, e);
            return Err(e);
        }
        Ok(edges)
    }
    async fn request_stop<L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
    ) -> Result<Outcome> {
        self.latched = self.latched.without(Signals::STOP_ACK);
        self.force = true;
        if let Err(e) = link.force_stop(h, true) {
            if hw::error::BusError::bus_kind(&e) == hw::Kind::Unsupported {
                self.force = false;
                return Err(Error::Unsupported(crate::Unsupported::ForceStop));
            }
            return Err(error::signals(e));
        }
        let mut wait = Paced::start(h, Wait::Stop, self.cfg.timeouts.stop);
        loop {
            match self.observe(link, h).await {
                Err(Error::Device(Fault::Fatal | Fault::Watchdog)) => return Ok(Outcome::Crashed),
                Err(e) => return Err(e),
                Ok(edges) if edges.contains(Signals::STOP_ACK) => {
                    return wait.ready(Ok(Outcome::Acknowledged));
                }
                Ok(_) => {}
            }
            if wait.not_yet(self.latched.0).await.is_err() {
                return Ok(Outcome::TimedOut);
            }
        }
    }
    async fn release<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        self.quiesce(ports, h).await?;
        self.settle(ports.power, h).await
    }
    /// The part of a shutdown that needs the votes.
    pub(crate) async fn quiesce<
        S: Scm + ?Sized,
        P: Power + ?Sized,
        L: Sideband + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.hush(ports.sideband, h)?;
        if self.force {
            ports
                .sideband
                .force_stop(h, false)
                .map_err(error::signals)?;
            self.force = false;
        }
        if self.initialized {
            self.vote(ports.power, h, Vote::Proxy, true).await?;
            self.vote(ports.power, h, Vote::Secure, true).await?;
            self.power_down(ports.secure, h).await?;
        }
        if self.owners != HOST {
            self.vote(ports.power, h, Vote::Secure, true).await?;
            self.assign(ports.secure, h, Operation::Reclaim).await?;
        }
        self.memory.release(h);
        Ok(())
    }
    /// The modem encrypts its memory first and refuses until it is done.
    /// The refusal is either the result of the call or its status, which a
    /// transport reports as a device error.
    /// linux: adsp_shutdown_poll_decrypt
    async fn power_down<S: Scm + ?Sized, H: Hal + ?Sized>(
        &mut self,
        s: &mut S,
        h: &H,
    ) -> Result<()> {
        const EINVAL: i32 = -22;
        let request = self.cfg.pas.shutdown();
        let mut wait = self
            .cfg
            .decrypt
            .map(|bound| Paced::start(h, Wait::Decrypt, bound));
        loop {
            let r = self.call(s, h, Operation::Shutdown, request).await;
            let refused = match r {
                Err(Error::Device(Fault::Service(code))) => code as i32 == EINVAL,
                Err(Error::Device(Fault::Transport(hw::Kind::Device))) => true,
                _ => false,
            };
            match &mut wait {
                Some(wait) if refused => {
                    if wait.not_yet_unread().await.is_err() {
                        return r;
                    }
                    self.uncertain = None;
                }
                _ => return r,
            }
        }
    }
    pub(crate) async fn settle<P: Power + ?Sized, H: Hal + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        for v in [Vote::Secure, Vote::Active, Vote::Proxy] {
            self.vote(p, h, v, false).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Quiesce a running image or a partially completed boot. The force
    /// indication is cleared even after timeout. An uncertain secure
    /// operation must first be resolved through [`Self::resolve`].
    pub async fn shutdown<
        S: Scm + ?Sized,
        P: Power + ?Sized,
        L: Sideband + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        mode: Stop,
    ) -> Result<Outcome> {
        if self.uncertain.is_some() {
            return Err(Error::Invalid(Invalid::Uncertain));
        }
        if self.idle() {
            return Ok(Outcome::Stopped);
        }
        let outcome = self.halt(ports.sideband, h, mode).await;
        if let Err(e) = self.release(ports, h).await {
            self.fail(h, e);
            return Err(e);
        }
        outcome
    }
    pub(crate) async fn halt<L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        link: &mut L,
        h: &H,
        mode: Stop,
    ) -> Result<Outcome> {
        if self.state == State::Running && mode == Stop::Graceful && self.cfg.stop {
            enter(h, &mut self.state, State::Stopping);
            self.request_stop(link, h).await
        } else {
            Ok(Outcome::Stopped)
        }
    }
}
