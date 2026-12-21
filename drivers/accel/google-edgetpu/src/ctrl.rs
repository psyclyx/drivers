//! Owner and resource state.
use crate::{
    Buffers, Config, Detected, Error, Fault, Invalid, Memory, Registers, Result, Snapshot,
    client::Slot,
    error::{queue, route},
    memory::{Arenas, Installed, Monitors},
    peer::External,
    power::Local,
    submit::Job,
    wire::Layout,
};
use gcip::kci;
use gcip_mailbox::Controller as Mailbox;
use gcip_runtime::{Power, Signals};
use gsa::{Image, Managed};
use hw::{Diag, DmaBuffer, Instant, Mmio, lifecycle::enter};

/// Controller lifecycle. Incomplete operations retain their reservations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Startup or wake in progress.
    Preparing,
    /// Ready for work.
    Running,
    /// A serialized resource or KCI transaction is in progress.
    Updating,
    /// Shutdown has started. Firmware may still own memory.
    Stopping,
    /// Processor stopped and unpowered, authenticated images retained.
    Suspended,
    /// Halt confirmed. Jobs and peer references must be resolved.
    Quiesced,
    /// DMA and processor ownership released.
    Stopped,
    /// Teardown required.
    Failed,
    /// Terminal device removal.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Preparing=>Configured,Running=>Running,Updating=>Configured,
    Stopping=>Configured,Suspended=>Stopped,Quiesced=>Stopped,Stopped=>Stopped,
    Failed=>Failed,Gone=>Failed,
}}

/// Exclusive ownership of one Rio processor, `J` in-flight jobs, `C`
/// virtual client slots and at most `F` host fence references per job.
/// Callers choose all capacities. A zero `F` supports unfenced work only.
pub struct Controller<M, D, const J: usize = 16, const C: usize = 4, const F: usize = 16> {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) last: Option<Error>,
    pub(crate) local: Local<M>,
    pub(crate) routes: [gs_ssmt::Controller<M, 64>; 2],
    pub(crate) detected: Option<Detected>,
    pub(crate) info: Option<kci::Info>,
    pub(crate) memory: Memory<D>,
    pub(crate) arenas: Arenas,
    pub(crate) monitors: Monitors<D>,
    pub(crate) image: Option<Installed>,
    pub(crate) control: Mailbox<M, D>,
    pub(crate) user: Mailbox<M, D, J>,
    pub(crate) external: [Option<External<M, D>>; 3],
    pub(crate) authority: Managed,
    pub(crate) power: Power,
    pub(crate) cooling: Option<u32>,
    pub(crate) signals: Signals,
    pub(crate) locked: u16,
    pub(crate) deadline: Option<Instant>,
    pub(crate) clients: [Option<Slot>; C],
    pub(crate) generation: u64,
    pub(crate) jobs: [Option<Job<F>>; J],
    pub(crate) removed_reset: bool,
}

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    /// Validate fixed resources and construct the owner without touching
    /// register or DMA contents.
    pub fn new(regs: Registers<M>, buffers: Buffers<D>, cfg: Config) -> Result<Self> {
        cfg.validate(C, J, F)?;
        let arenas = Arenas::new(&buffers)?;
        let [left, right] = regs.routes;
        let bank = |m| gs_ssmt::Controller::new(m, cfg.routes).map_err(route);
        let [first, second, third] = regs.peers;
        let [one, two, three] = buffers.peers;
        Ok(Self {
            cfg,
            state: State::Attached,
            last: None,
            local: Local::new(regs.processor, regs.shareability),
            routes: [bank(left)?, bank(right)?],
            detected: None,
            info: None,
            memory: buffers.memory,
            arenas,
            monitors: Monitors::new(buffers.telemetry, buffers.hardware)?,
            image: None,
            control: Mailbox::new(regs.control, buffers.control, cfg.control).map_err(queue)?,
            user: Mailbox::new(regs.user, buffers.user, cfg.user).map_err(queue)?,
            external: [
                External::new(first, one)?,
                External::new(second, two)?,
                External::new(third, three)?,
            ],
            authority: Managed::new(Image::Tpu),
            power: Power::default(),
            cooling: None,
            signals: Signals::default(),
            locked: 0,
            deadline: None,
            clients: [const { None }; C],
            generation: 0,
            jobs: [const { None }; J],
            removed_reset: false,
        })
    }
    /// Return every allocation after confirmed shutdown or external reset.
    pub fn into_buffers(self) -> Buffers<D> {
        let (telemetry, hardware) = self.monitors.into_buffers();
        Buffers {
            memory: self.memory,
            control: self.control.into_buffer(),
            user: self.user.into_buffer(),
            telemetry,
            hardware,
            peers: self.external.map(|x| x.map(|e| e.queues)),
        }
    }
    /// Immutable hardware profile.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent transition failure or nonfatal recovery cause.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Last discovered local power state.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Most recent firmware identity exchange.
    pub const fn firmware(&self) -> Option<kci::Info> {
        self.info
    }
    /// Signed image version tuple.
    pub fn versions(&self) -> Option<[u32; 4]> {
        self.image.as_ref().map(|i| i.versions)
    }
    /// Verified memory plan retained through final unmapping.
    pub fn layout(&self) -> Option<Layout> {
        self.image.as_ref().map(|i| i.layout)
    }
    /// Firmware and per-client event state.
    pub const fn signals(&self) -> &Signals {
        &self.signals
    }
    /// Take the pending telemetry mask.
    pub fn take_logs(&mut self) -> u16 {
        self.signals.take_telemetry()
    }
    /// Take the inactivity timeout mask by PASID.
    pub fn take_inactive(&mut self) -> u16 {
        self.signals.take_inactive() as u16
    }
    /// Latched job lockups by virtual context ID.
    pub const fn lockups(&self) -> u16 {
        self.locked
    }
    /// Last confirmed platform floor in kHz.
    pub const fn rate(&self) -> Option<u32> {
        self.power.rate()
    }
    /// Observe the clock controller's PLL separately from the requested floor.
    /// An unrecognized multiplier may indicate a transition in progress.
    pub fn observed_rate(&self, cmu: &impl Mmio) -> Result<Option<crate::wire::Rate>> {
        self.running()?;
        match cmu.read(crate::regs::PLL_CON3) {
            u32::MAX => Err(Error::Gone),
            value => Ok(crate::wire::Rate::decode(value)),
        }
    }
    /// Current firmware authority state.
    pub const fn ownership(&self) -> gsa::Ownership {
        self.authority.ownership()
    }
    /// Whether a secure or kernel request may still be owned by a peer.
    pub const fn pending(&self) -> bool {
        self.authority.pending() || self.control.pending().is_some()
    }
    /// Snapshot nonsecure CPU and power state, including a 64-bit
    /// timestamp. Implement native 64-bit MMIO on the processor view.
    pub fn snapshot(&mut self, h: &(impl Diag + ?Sized)) -> Result<Snapshot> {
        self.running()?;
        let result = self
            .control
            .boot_stage()
            .map_err(queue)
            .and_then(|boot| self.local.snapshot(boot));
        result.map_err(|e| self.fail(h, e))
    }
    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail(&mut self, h: &(impl Diag + ?Sized), error: Error) -> Error {
        self.last = Some(error);
        self.deadline = None;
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
    pub(crate) fn updated<T>(&mut self, h: &(impl Diag + ?Sized), result: Result<T>) -> Result<T> {
        match result {
            Ok(_) | Err(Error::Device(Fault::Status(_))) => {
                enter(h, &mut self.state, State::Running);
                result
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }
}
