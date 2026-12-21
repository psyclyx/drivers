//! Processor owner, control mailbox and persistent resources.
use crate::{
    Arenas, Buffers, Config, Detected, Error, Fault, Invalid, Memory, Registers, Result, Snapshot,
    client::Slot,
    error::{queue, resource, route},
    memory::{IMAGE_GRANTS, Installed},
    power::Local,
    submit::Job,
    wire::LogStatus,
};
use gcip::{
    image::{Region, Target},
    kci::{self, Request},
    telemetry::Record,
    usage::Report,
};
use gcip_mailbox::{Controller as Mailbox, Telemetry};
use gcip_runtime::{Domain, Lease, Power, Provider, Signals};
use gsa::{Image, Managed};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};

/// Owner lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access yet.
    Attached,
    /// Authenticating and booting.
    Preparing,
    /// Accepting work.
    Running,
    /// Exclusive management operation in progress.
    Updating,
    /// Waiting for confirmed processor shutdown.
    Stopping,
    /// Processor stopped. Fence and domain ownership can be withdrawn.
    Quiesced,
    /// Teardown succeeded and the controller may restart.
    Stopped,
    /// Recovery and explicit quiescence required.
    Failed,
    /// Terminal removal. Retain mappings until external reset.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Preparing=>Configured,Running=>Running,Updating=>Configured,
    Stopping=>Configured,Quiesced=>Stopped,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// Callisto processor and virtual devices. `J` is the total software
/// command capacity across `C` virtual-device slots.
pub struct Controller<M, D, const J: usize = 16, const C: usize = 4> {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) last: Option<Error>,
    pub(crate) local: Local<M>,
    pub(crate) routes: [gs_ssmt::Controller<M>; 2],
    pub(crate) detected: Option<Detected>,
    pub(crate) transactions: Option<u32>,
    pub(crate) info: Option<kci::Info>,
    pub(crate) memory: Memory<D>,
    pub(crate) pool: [Option<Region>; 5],
    pub(crate) control: Mailbox<M, D>,
    pub(crate) user: Mailbox<M, D, J>,
    pub(crate) fences: Option<Mailbox<M, D>>,
    pub(crate) log: Option<Telemetry<D>>,
    pub(crate) trace: Option<Telemetry<D>>,
    pub(crate) image: Option<Installed>,
    pub(crate) lease: Lease<IMAGE_GRANTS>,
    pub(crate) authority: Managed,
    pub(crate) power: Power,
    pub(crate) cooling: Option<u32>,
    pub(crate) signals: Signals,
    pub(crate) clients: [Option<Slot>; C],
    pub(crate) generation: u64,
    pub(crate) jobs: [Option<Job>; J],
    pub(crate) removed_reset: bool,
}
impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize> Controller<M, D, J, C> {
    /// Validate memory topology, queue capacities and immutable policy.
    /// Construction never touches hardware.
    pub fn new(regs: Registers<M>, buffers: Buffers<D>, cfg: Config) -> Result<Self> {
        cfg.validate(C, J)?;
        let Buffers { memory, arenas } = buffers;
        let pool = memory.validate(&arenas)?;
        let [idma, inst] = regs.routes;
        let bank = |r| gs_ssmt::Controller::new(r, cfg.routes).map_err(route);
        let fences = match (regs.fences, arenas.fences, cfg.fences) {
            (Some(r), Some(d), Some(m)) => Some(Mailbox::new(r, d, m).map_err(queue)?),
            (None, None, None) => None,
            _ => return Err(Invalid::Config.into()),
        };
        Ok(Self {
            cfg,
            state: State::Attached,
            last: None,
            local: Local::new(regs.processor, regs.shareability),
            routes: [bank(idma)?, bank(inst)?],
            detected: None,
            transactions: None,
            info: None,
            memory,
            pool,
            control: Mailbox::new(regs.control, arenas.control, cfg.control).map_err(queue)?,
            user: Mailbox::new(regs.user, arenas.user, cfg.user).map_err(queue)?,
            fences,
            log: arenas.log.map(Telemetry::new).transpose().map_err(queue)?,
            trace: arenas
                .trace
                .map(Telemetry::new)
                .transpose()
                .map_err(queue)?,
            image: None,
            lease: Lease::new(Target::Dsp, Domain::Firmware),
            authority: Managed::new(Image::Dsp),
            power: Power::default(),
            cooling: None,
            signals: Signals::default(),
            clients: [const { None }; C],
            generation: 0,
            jobs: [const { None }; J],
            removed_reset: false,
        })
    }
    /// Return all DMA views. Only reuse after shutdown or confirmed
    /// platform reset and revoked external grants.
    pub fn into_buffers(self) -> Buffers<D> {
        Buffers {
            memory: self.memory,
            arenas: Arenas {
                control: self.control.into_buffer(),
                user: self.user.into_buffer(),
                fences: self.fences.map(Mailbox::into_buffer),
                log: self.log.map(Telemetry::into_buffer),
                trace: self.trace.map(Telemetry::into_buffer),
            },
        }
    }
    /// Immutable boot policy.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current service lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent recovery-triggering error.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Last observed silicon versions.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Successful identification reply.
    pub const fn firmware(&self) -> Option<kci::Info> {
        self.info
    }
    /// Instruction bus data transfers during MCU boot.
    pub const fn transactions(&self) -> Option<u32> {
        self.transactions
    }
    /// Coalesced reverse control state.
    pub const fn signals(&self) -> &Signals {
        &self.signals
    }
    /// Consume pending per-core logger notifications.
    pub fn take_logs(&mut self) -> u16 {
        self.signals.take_telemetry()
    }
    /// Last confirmed clock request, in kHz.
    pub const fn rate(&self) -> Option<u32> {
        self.power.rate()
    }
    /// Last confirmed secure-service state.
    pub const fn ownership(&self) -> gsa::Ownership {
        self.authority.ownership()
    }
    /// Is an authentication or manager operation unresolved?
    pub const fn pending(&self) -> bool {
        self.authority.pending() || self.control.pending().is_some()
    }
    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        self.last = Some(error);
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
    pub(crate) fn updated<H: Diag + ?Sized, T>(&mut self, h: &H, result: Result<T>) -> Result<T> {
        match result {
            Ok(_) | Err(Error::Device(Fault::Status(_))) => {
                enter(h, &mut self.state, State::Running);
                result
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }
    pub(crate) fn healthy(&self) -> Result<()> {
        if let Some(reason) = self.signals.crash() {
            return Err(Fault::Crash(reason).into());
        }
        Ok(())
    }
    pub(crate) async fn command<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        req: Request<'_>,
    ) -> Result<u32> {
        let signals = &mut self.signals;
        let r = self
            .control
            .control(h, req, |r| signals.accept(Target::Dsp, p, r))
            .await
            .map_err(queue)?;
        self.healthy()?;
        if r.code != 0 {
            return Err(Fault::Status(r.code).into());
        }
        Ok(r.value)
    }
    /// Dispatch one unsolicited firmware message, returning whether any
    /// progress was made. Repeat until idle.
    pub fn service<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
    ) -> Result<bool> {
        self.running()?;
        let signals = &mut self.signals;
        let result = self
            .control
            .service(h, |r| signals.accept(Target::Dsp, p, r))
            .map_err(queue)
            .and_then(|v| self.healthy().map(|()| v));
        result.map_err(|e| self.fail(h, e))
    }
    /// Read boot and watchdog state while powered.
    pub fn snapshot<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Snapshot> {
        self.running()?;
        self.local.snapshot().map_err(|e| self.fail(h, e))
    }
    /// Request an immediate platform rate floor, in kHz.
    pub async fn rate_floor<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        self.running()?;
        if khz == 0 {
            return Err(Invalid::Config.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = self.power.set(h, p, khz).await.map_err(resource);
        self.updated(h, result)
    }
    async fn policy<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        request: Request<'_>,
    ) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Updating);
        let result = self.command(h, p, request).await.map(|_| ());
        self.updated(h, result)
    }
    /// Update firmware DVFS limits. Zero means unconstrained.
    pub async fn frequency<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        min: u32,
        max: u32,
    ) -> Result<()> {
        if max != 0 && min > max {
            return Err(Invalid::Config.into());
        }
        self.policy(h, p, Request::Frequency { min, max }).await
    }
    /// Set the firmware thermal-control enable flag.
    pub async fn thermal<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        enable: bool,
    ) -> Result<()> {
        self.policy(h, p, Request::Thermal(enable)).await
    }
    /// Supply a cooling ceiling in kHz. Zero requests a thermal pause.
    /// A powered-down device stages the limit for its next handshake.
    pub async fn throttle<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            self.policy(h, p, Request::Throttling(khz)).await?;
        }
        self.cooling = Some(khz);
        Ok(())
    }
    /// Last accepted cooling limit in kHz, including a staged limit.
    pub const fn cooling_limit(&self) -> Option<u32> {
        self.cooling
    }
    /// Read v2 usage metrics before the next control transaction.
    pub async fn usage<'a, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        output: &'a mut [u8],
    ) -> Result<Report<'a>> {
        if output.len() < kci::USAGE {
            return Err(Invalid::Memory.into());
        }
        self.policy(h, p, Request::Usage(kci::Metrics::V2)).await?;
        self.control.usage(h, output).map_err(queue)
    }
    /// Read a complete MCU log record into caller storage.
    pub fn log(
        &mut self,
        h: &(impl Barrier + ?Sized),
        output: &mut [u8],
    ) -> Result<Option<Record>> {
        self.running()?;
        self.log
            .as_mut()
            .ok_or(Invalid::Config)?
            .log(h, output)
            .map_err(queue)
    }
    /// Drain MCU trace bytes, leaving excess data in the ring.
    pub fn trace(&mut self, h: &(impl Barrier + ?Sized), output: &mut [u8]) -> Result<usize> {
        self.running()?;
        self.trace
            .as_mut()
            .ok_or(Invalid::Config)?
            .read(h, output)
            .map_err(queue)
    }
    /// Read a core's shared telemetry status after its notification.
    pub fn logger(&self, h: &(impl Barrier + ?Sized), core: usize) -> Result<LogStatus> {
        self.running()?;
        let image = self.image.as_ref().ok_or(Invalid::State)?;
        if image.diagnostics.logs.get(core).is_none_or(Option::is_none) {
            return Err(Invalid::Config.into());
        }
        let mut data = [0; 8];
        self.memory
            .shared
            .snapshot(h, image.layout.logger(core)?, &mut data)
            .map_err(resource)?;
        Ok(LogStatus::parse(&data))
    }
}
