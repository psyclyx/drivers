//! Register lifecycle, exclusive session binding and two-class FIFO.
//! The ordered worker follows bigo.c and bigo_prioq.c.

use crate::{
    Access, Buffer, Capabilities, Demand, Error, Id, Invalid, Job, Profile, Result, Revision,
    Session, Status, Stream, Token, Unsupported, Wait, Work, irq::Running, regs as r,
    session::Mapping,
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Instant, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use video::{Arena, Memory};

/// Maximum number of independently scheduled instances, BIGO_MAX_INST_NUM.
pub const CLIENTS: usize = 16;

/// Bounded waits and idle-demotion policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Frame IRQ watchdog.
    pub frame: Bound,
    /// Bus and engine disable acknowledgement.
    pub disable: Bound,
    /// Inactivity period before dropping stream contributions.
    pub idle: Duration,
}
impl Timeouts {
    /// bigo_io.h and bigo_worker_thread. Wake early for interrupts.
    pub const LINUX: Self = Self {
        frame: Bound::new(ms(1000), us(100)),
        disable: Bound::new(ms(10), ms(1)),
        idle: ms(1000),
    };
}

/// Immutable hardware policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Public register variant.
    pub revision: Revision,
    /// Number of complete dwords in the mapped aperture.
    pub words: u16,
    /// Optional exact product identity.
    pub product: Option<u32>,
    /// Required hardware capabilities.
    pub required: Capabilities,
    /// Wait and activity policy.
    pub timeouts: Timeouts,
}
impl Config {
    /// AV1 engine and default Linux waits.
    pub const fn new(revision: Revision, words: u16) -> Self {
        Self {
            revision,
            words,
            product: None,
            required: Capabilities::AV1,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Required byte extent.
    pub const fn bytes(self) -> usize {
        self.words as usize * 4
    }
    fn validate(self) -> Result<()> {
        if self.words < r::MIN_WORDS || self.product == Some(u32::MAX) {
            return Err(Invalid::Config.into());
        }
        for limit in [self.timeouts.frame, self.timeouts.disable] {
            if !limit.is_paced() {
                return Err(Invalid::Config.into());
            }
        }
        Ok(())
    }
}

/// Read-only identity retained across the running lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Raw product ID.
    pub product: u32,
    /// Raw capabilities including unrecognized bits.
    pub capabilities: Capabilities,
}

/// One core's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No register access.
    Attached,
    /// Validating identity and waiting for idle.
    Starting,
    /// Available for the highest-priority queued work.
    Running,
    /// Job running, waiting for IRQ.
    Executing,
    /// IRQ recorded, waiting for AXI completion.
    Draining,
    /// Disable requested.
    Aborting,
    /// Core idle and all queued work withdrawn.
    Stopped,
    /// Protocol failure, recovery required.
    Failed,
    /// Register aperture lost. Isolate DMA independently.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Starting=>Configured,Running=>Running,Executing=>Running,Draining=>Running,
    Aborting=>Reset,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// Snapshot of the next job and the load to be supported at start.
/// A new workload or a priority change invalidates the snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dispatch {
    pub(crate) token: Token,
    pub(crate) work: Work,
    demand: Demand,
}
impl Dispatch {
    /// Submission to publish.
    pub const fn token(self) -> Token {
        self.token
    }
    /// Direction and bit depth for this job.
    pub const fn work(self) -> Work {
        self.work
    }
    /// Input to [`crate::Policy::vote`].
    pub const fn demand(self) -> Demand {
        self.demand
    }
}

/// Owner of one core, `S` sessions and up to `N` active mappings per session.
pub struct Controller<'a, M, D, const S: usize = 4, const N: usize = 16> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) identity: Option<Identity>,
    pub(crate) clients: [Option<Session<'a, D, N>>; S],
    pub(crate) current: Option<Running>,
    pub(crate) protected: Option<crate::security::Frame>,
    pub(crate) last: Option<Instant>,
    pub(crate) fault: Option<Error>,
    serial: u64,
}

pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
pub(crate) fn status(m: &impl Mmio) -> Result<Status> {
    read(m, r::BIGO_REG_STAT).map(Status)
}

impl<'a, M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'a, M, D, S, N> {
    /// Validate table limits and configuration without touching registers.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        if S == 0 || S > CLIENTS || N == 0 || N > 64 {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
            identity: None,
            clients: core::array::from_fn(|_| None),
            current: None,
            protected: None,
            last: None,
            fault: None,
            serial: 0,
        })
    }
    /// Active placement policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Engine state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identification obtained at start.
    pub const fn identity(&self) -> Option<Identity> {
        self.identity
    }
    /// Last failed hardware operation.
    pub const fn last_error(&self) -> Option<Error> {
        self.fault
    }
    /// Job that owns the DMA engine, including during recovery.
    pub fn current(&self) -> Option<Token> {
        self.current.map(|c| c.job.token)
    }
    /// Transfer all register shadows and DMA mappings back after a
    /// successful stop or external bus isolation.
    pub fn into_buffers(self) -> [Option<Session<'a, D, N>>; S]
    where
        D: DmaBuffer,
    {
        self.clients
    }

    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        self.fault = Some(error);
        enter(
            h,
            &mut self.state,
            if error == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        error
    }
    fn available(&self) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            State::Running | State::Executing | State::Draining => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }
    fn discover(&self) -> Result<Identity> {
        let product = read(&self.regs, r::BIGO_REG_PRODUCT)?;
        let capabilities = Capabilities(read(&self.regs, r::BIGO_REG_CFG)?);
        if self.cfg.product.is_some_and(|expected| expected != product) {
            return Err(Unsupported::Product(product).into());
        }
        if !capabilities.contains(self.cfg.required) {
            return Err(Unsupported::Capability(self.cfg.required.0 & !capabilities.0).into());
        }
        Ok(Identity {
            product,
            capabilities,
        })
    }

    pub(crate) async fn disable<H: Sleep + Barrier + Diag + ?Sized>(
        &self,
        h: &H,
    ) -> Result<Status> {
        let initial = status(&self.regs)?;
        let clear = initial.disable(self.cfg.revision);
        if clear != initial.0 {
            h.fence(Fence::DmaWrite);
            self.regs.write(r::BIGO_REG_STAT, clear);
        }
        wait::until(h, Wait::Idle, self.cfg.timeouts.disable, || {
            match status(&self.regs) {
                Err(e) => Some(Err(e)),
                Ok(v) if v.idle() && !v.contains(Status::IRQ) => Some(Ok(())),
                Ok(_) => None,
            }
        })
        .await??;
        h.fence(Fence::DmaRead);
        Ok(initial)
    }

    /// Verify the core before disabling inherited work. Caller must own
    /// the entire engine and keep any inherited mappings valid until idle.
    pub async fn start<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Identity> {
        match self.state {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let identity = match self.discover() {
            Err(Error::Gone) => return Err(self.fail(h, Error::Gone)),
            other => other?,
        };
        self.identity = Some(identity);
        enter(h, &mut self.state, State::Starting);
        self.disable(h).await.map_err(|e| self.fail(h, e))?;
        self.fault = None;
        enter(h, &mut self.state, State::Running);
        Ok(identity)
    }

    /// Controller-local generation shared by mappings, jobs and sessions.
    fn generation(&self) -> Result<u64> {
        self.serial
            .checked_add(1)
            .ok_or_else(|| Invalid::Exhausted.into())
    }

    /// Install a trusted register layout and exclusively owned register
    /// shadow. Both slices cover the entire aperture.
    pub fn open(
        &mut self,
        fields: Profile<'a>,
        image: &'a mut [u32],
        stream: Stream,
    ) -> Result<Id> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if fields.fields().len() != usize::from(self.cfg.words) {
            return Err(Invalid::Length.into());
        }
        let slot = self
            .clients
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let id = Id {
            slot: slot as u8,
            generation: self.generation()?,
        };
        self.clients[slot] = Some(Session::new(id, fields, image, stream)?);
        self.serial = id.generation;
        Ok(id)
    }
    /// Session state and latest register response.
    pub fn session(&self, id: Id) -> Result<&Session<'a, D, N>> {
        self.clients
            .get(id.index())
            .and_then(Option::as_ref)
            .filter(|v| v.id == id)
            .ok_or_else(|| Invalid::Session.into())
    }
    pub(crate) fn client(&mut self, id: Id) -> Result<&mut Session<'a, D, N>> {
        self.clients
            .get_mut(id.index())
            .and_then(Option::as_mut)
            .filter(|v| v.id == id)
            .ok_or_else(|| Invalid::Session.into())
    }
    /// Change the priority and future workload of an idle session.
    pub fn configure(&mut self, id: Id, stream: Stream) -> Result<()> {
        stream.load()?;
        let c = self.client(id)?;
        c.idle()?;
        c.stream = stream;
        c.demand = None;
        Ok(())
    }
    /// Return all session buffers and register storage when idle.
    pub fn close(&mut self, id: Id) -> Result<Session<'a, D, N>> {
        self.session(id)?.idle()?;
        self.clients[id.index()]
            .take()
            .ok_or_else(|| Invalid::Session.into())
    }

    /// Validate a proposed mapping against all clients before transferring ownership.
    pub fn check_mapping(&self, id: Id, d: &D) -> Result<Arena> {
        let c = self.session(id)?;
        c.idle()?;
        if c.mappings.iter().all(Option::is_some) {
            return Err(Invalid::Capacity.into());
        }
        let area = Arena::of(d).map_err(|_| Invalid::Buffer)?;
        if area.base() == 0 {
            return Err(Invalid::Buffer.into());
        }
        if self
            .clients
            .iter()
            .flatten()
            .flat_map(|s| s.mappings.iter().flatten())
            .any(|m| area.overlaps(m.area))
        {
            return Err(Invalid::Alias.into());
        }
        Ok(area)
    }
    /// Transfer an IOMMU-mapped buffer to the session.
    pub fn map(&mut self, id: Id, dma: D, access: Access) -> Result<Buffer> {
        let area = self.check_mapping(id, &dma)?;
        let generation = self.generation()?;
        let c = self.client(id)?;
        let slot = c
            .mappings
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let key = Buffer {
            id,
            index: slot as u8,
            generation,
        };
        c.mappings[slot] = Some(Mapping {
            key,
            dma,
            area,
            access,
        });
        self.serial = generation;
        Ok(key)
    }
    /// Reclaim an idle mapping, invalidating the key.
    pub fn unmap(&mut self, key: Buffer) -> Result<D> {
        let c = self.client(key.id)?;
        c.idle()?;
        c.find(key)?;
        c.mappings[key.index()]
            .take()
            .map(|m| m.dma)
            .ok_or_else(|| Invalid::Buffer.into())
    }
    /// Write a CPU-owned subrange with cache maintenance.
    pub fn write(&mut self, key: Buffer, offset: u32, data: &[u8]) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.client(key.id)?.write(key, offset, data)
    }
    /// Read a completed or idle buffer.
    pub fn read<B: Barrier + ?Sized>(
        &self,
        h: &B,
        key: Buffer,
        offset: u32,
        dst: &mut [u8],
    ) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.session(key.id)?.read(h, key, offset, dst)
    }

    /// Validate and privately copy an image. Each session can queue at
    /// most one job and must release its completion before reuse.
    #[inline]
    pub fn enqueue(&mut self, id: Id, job: Job<'_>) -> Result<Token> {
        self.available()?;
        let token = Token {
            id,
            serial: self.generation()?,
        };
        let revision = self.cfg.revision;
        self.client(id)?.prepare(revision, token, job)?;
        self.serial = token.serial;
        Ok(token)
    }
    /// Withdraw a queued job before it reaches hardware.
    pub fn cancel(&mut self, token: Token) -> Result<()> {
        if self.current() == Some(token) || self.holds(token) {
            return Err(Invalid::Busy.into());
        }
        let c = self.client(token.id)?;
        if c.pending() != Some(token) {
            return Err(Invalid::Token.into());
        }
        c.job = None;
        Ok(())
    }
    /// Discard the readback image and unlock all frame mappings.
    pub fn release(&mut self, token: Token) -> Result<()> {
        if self.holds(token) {
            return Err(Invalid::Busy.into());
        }
        let c = self.client(token.id)?;
        if c.done.is_none_or(|d| d.token != token) {
            return Err(Invalid::Token.into());
        }
        c.done = None;
        Ok(())
    }

    /// Select the next foreground job or the oldest background job when
    /// no foreground jobs are waiting. No hardware access.
    #[inline]
    pub fn next_job(&self) -> Result<Option<Dispatch>> {
        self.available()?;
        if self.current.is_some() || self.protected.is_some() {
            return Err(Invalid::Busy.into());
        }
        let jobs = self
            .clients
            .iter()
            .flatten()
            .filter_map(|s| s.job.map(|p| (s.stream.priority, p)));
        let Some((_, job)) = jobs.min_by_key(|(priority, p)| (*priority, p.token.serial)) else {
            return Ok(None);
        };
        let mut demand = Demand::default();
        for c in self.clients.iter().flatten() {
            let work = if c.id == job.token.id {
                Some(job.work)
            } else {
                c.demand
            };
            if let Some(w) = work {
                demand.add(c.stream, w)?;
            }
        }
        Ok(Some(Dispatch {
            token: job.token,
            work: job.work,
            demand,
        }))
    }
    /// Mark streams inactive after a completely idle interval.
    /// A true result permits the caller to apply the idle vote.
    pub fn expire(&mut self, now: Instant) -> Result<bool> {
        self.available()?;
        if self.protected.is_some() || self.clients.iter().flatten().any(|c| c.job.is_some()) {
            return Ok(false);
        }
        if self
            .last
            .is_some_and(|at| now.since(at) < self.cfg.timeouts.idle)
        {
            return Ok(false);
        }
        self.idle_streams();
        Ok(true)
    }
    pub(crate) fn idle_streams(&mut self) {
        for c in self.clients.iter_mut().flatten() {
            c.demand = None;
        }
        self.last = None;
    }
}
