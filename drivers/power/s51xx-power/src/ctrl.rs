//! GPIO power, PCIe ownership and reset policy.
mod run;
mod sequence;
mod timing;

use crate::{Invalid, Pins, Result, Speed, irq::Runtime};
use gpio::Direction;
use hw::{Diag, error::BusError, lifecycle::enter, wait};
use sequence::Plan;
pub use timing::Timeouts;

hw::flags! {
    /// Integration options. All are selected by the host.
    pub struct Flags(u16){
        /// Use the dedicated DCXO buffer before repeated cold boots.
        DCXO=0,"dcxo";
        /// Include modem PMIC OTP and reset commands.
        PMIC=1,"pmic";
        /// Toggle AP_ACTIVE on a new dump assertion.
        DUMP_TOGGLE=2,"dump-toggle";
        /// AP_ACTIVE follows the panel instead of system suspend.
        DISPLAY=3,"display";
        /// Allow system sleep with an active link during a voice call.
        VOICE=4,"voice";
        /// Keep awake during CP warm reset on voice calls.
        WATCH_WARM=5,"watch-warm";
        /// Start at Gen1 on runtime wake.
        ADAPTIVE=6,"adaptive";
        /// Peer active IRQ is not wired to a wake-capable pad.
        ACTIVE_NO_WAKE=7,"active-no-wake";
        /// Remove the PCIe link before asserting power-off on shutdown.
        LINK_FIRST=8,"link-first";
        /// Require warm-reset acknowledgement before continuing.
        REQUIRE_WARM_ACK=9,"require-warm-ack";
        /// Prohibit link substates even on runtime wake or recovery.
        NO_L1=10,"no-l1";
    }
}
/// GPIO mapping and reset policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<P> {
    /// Logical sideband pins.
    pub pins: Pins<P>,
    /// Explicit provider and modem options.
    pub flags: Flags,
    /// Deadlines and delays.
    pub timeouts: Timeouts,
}
impl<P> Config<P> {
    /// Standard timing. Features are opt-in.
    pub const fn new(pins: Pins<P>) -> Self {
        Self {
            pins,
            flags: Flags::NONE,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// PCIe link requirements. The platform supplies maximum width and speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// Gen1, one lane for ROM.
    Rom,
    /// All supported lanes.
    Runtime(Speed),
}
impl Link {
    /// Requested generation.
    pub const fn speed(self) -> Speed {
        match self {
            Self::Rom => Speed::Minimum,
            Self::Runtime(s) => s,
        }
    }
}
/// PCI function transition. Interrupts remain masked across each one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Function {
    /// Assign BARs and MSI and snapshot the first settings.
    Attach,
    /// Save PCI state and enter D3hot.
    Suspend,
    /// Return to D0 with the initial boot snapshot.
    RestoreBoot,
    /// Return to D0 with the latest saved settings.
    RestoreRuntime,
    /// Isolate a lost link without accessing the endpoint. Keep
    /// reservations and the last recoverable snapshot.
    Contain,
    /// Discard the quiescent function and its reservations.
    Detach,
}
/// Ordered external operations. The host owns all provider handles.
/// Reject a request without committing it or reconcile it before retry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Install or revoke the shared data and interrupt mappings.
    Access(bool),
    /// Reapply access permissions after system sleep.
    RestoreAccess,
    /// Train or shut down the root link.
    Root(Option<Link>),
    /// Configure the modem function.
    Function(Function),
    /// Mask and synchronize, or enable, all modem MSI sources.
    Vectors(bool),
    /// Permit or inhibit L1 substates.
    L1(bool),
    /// Confirm the reestablished link to the CP.
    LinkAck,
    /// Change negotiated link speed with traffic quiesced.
    Speed(Speed),
    /// DCXO read, power and second read, including settling times.
    ClockRestart,
    /// Final clock buffer shutdown program.
    ClockShutdown,
    /// Read the PMIC version and run its warm-reset program.
    PmicReset,
    /// Synchronize CPIF kernel time before changing AP_ACTIVE.
    Time,
}
/// Reset kind. The caller has drained all traffic and synchronized
/// sideband interrupts before requesting a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    /// Full GPIO power cycle.
    Cold,
    /// Reset via CP and PMIC handshake.
    Warm,
    /// Prepare boot into a diagnostic session.
    Dump {
        /// Suppress the dump line on the standard interface.
        silent: bool,
        /// A full cycle is required after an unacknowledged reset.
        cold: bool,
    },
    /// Pulse the dedicated partial reset while preserving memory.
    Partial,
}
/// Handoff to normal or diagnostic shared-memory service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// Normal CPIF handshake.
    Normal,
    /// Boot the dump image.
    Dump,
    /// Restore a retained dump after partial reset.
    Partial,
}
/// Serialized worker operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// First or fresh cold boot.
    Start,
    /// Reset an attached modem.
    Reset(Reset),
    /// Grant memory and train the PCIe ROM link.
    Rom,
    /// Complete ROM handoff or start after external image delivery.
    Boot(Boot),
    /// Enter runtime link sleep. Use [`Controller::idle`] so that the
    /// host can recheck pending traffic after the drain period.
    Sleep,
    /// Wait for a wake indication and restore the link.
    Wake,
    /// Recover an isolated endpoint after unexpected PCIe link loss.
    Recover,
    /// Apply a directed speed change.
    Speed(Speed),
    /// Permit link substates or inhibit them for latency-sensitive
    /// traffic. Retained over runtime sleep and PCIe recovery.
    /// linux: cpif_tp_monitor.c and s51xx_pcie_l1ss_ctrl.
    L1(bool),
    /// System suspend, independent of runtime link sleep.
    Suspend,
    /// Restore system access and resample a deferred wake interrupt.
    SystemResume,
    /// Update AP_ACTIVE from panel status.
    Display(bool),
    /// Assert the dump indication if the CP is active.
    AnnounceDump,
    /// Power down for reuse.
    Stop,
    /// Final shutdown including clock shutdown where selected.
    Shutdown,
}
/// Stable public stages. [`State::Transition`] retains the unfinished
/// [`Operation`], accessible with [`Controller::operation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No resources acquired.
    New,
    /// Sequence in progress.
    Transition,
    /// Powered, ready for image delivery or registration.
    Powered,
    /// PCIe ROM is accessible.
    Rom,
    /// CPIF is negotiating.
    Booting,
    /// Normal operation.
    Online,
    /// Runtime link down.
    Asleep,
    /// Diagnostic session.
    Dump,
    /// CP active deasserted.
    Crashed,
    /// Unexpected link loss.
    Lost,
    /// Power removed.
    Stopped,
}
hw::staged! {State{New=>Attached,Transition=>Configured,Powered=>Reset,Rom=>Handoff,
Booting=>Handoff,Online=>Running,Asleep=>Stopped,Dump=>Running,Crashed=>Failed,
Lost=>Failed,Stopped=>Stopped}}

/// Committed host resources, including those held after a failed step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Resources {
    /// Shared access is installed.
    pub access: bool,
    /// Last active root-link request.
    pub root: Option<Link>,
    /// Function assignments are reserved.
    pub assigned: bool,
    /// Function in D0 with configuration restored.
    pub live: bool,
    /// Host vectors enabled.
    pub vectors: bool,
    /// Link substates permitted.
    pub l1: bool,
}
impl Resources {
    fn commit(&mut self, request: Request) {
        match request {
            Request::Access(on) => self.access = on,
            Request::Root(link) => {
                self.root = link;
                if link.is_none() {
                    self.l1 = false;
                }
            }
            Request::Function(f) => match f {
                Function::Attach | Function::RestoreBoot | Function::RestoreRuntime => {
                    self.assigned = true;
                    self.live = true;
                }
                Function::Suspend | Function::Contain => self.live = false,
                Function::Detach => {
                    self.live = false;
                    self.assigned = false;
                }
            },
            Request::Vectors(on) => self.vectors = on,
            Request::L1(on) => self.l1 = on,
            Request::Speed(speed) => self.root = Some(Link::Runtime(speed)),
            _ => {}
        }
    }
}
/// One modem power owner. All effects go through borrowed GPIO and
/// provider handles, which remain valid across cancellation.
#[must_use]
pub struct Controller<P> {
    pub(crate) cfg: Config<P>,
    pub(crate) state: State,
    held: Resources,
    next: Option<Plan>,
    settling: wait::Delay,
    pub(crate) runtime: Runtime,
    ever: bool,
    partial: bool,
    lost: bool,
}
impl<P: Copy + Eq> Controller<P> {
    /// Validate settings without GPIO or provider access.
    pub fn new(cfg: Config<P>) -> Result<Self> {
        cfg.pins.validate()?;
        if !cfg.timeouts.valid()
            || cfg.flags.contains(Flags::WATCH_WARM)
                && (!cfg.flags.contains(Flags::VOICE) || cfg.pins.warm.is_none())
        {
            return Err(Invalid::Policy.into());
        }
        Ok(Self {
            cfg,
            state: State::New,
            held: Resources::default(),
            next: None,
            settling: wait::Delay::new(),
            runtime: Runtime::default(),
            ever: false,
            partial: false,
            lost: false,
        })
    }
    /// Initialize owned lines after pad setup. This is optional when
    /// the host has already configured the equivalent safe levels.
    pub fn configure<G: Direction<Pin = P> + ?Sized>(&self, g: &mut G) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.cfg.pins.configure(g)
    }
    /// Immutable settings.
    pub const fn config(&self) -> &Config<P> {
        &self.cfg
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Unfinished operation.
    pub fn operation(&self) -> Option<Operation> {
        self.next.as_ref().map(|p| p.operation)
    }
    /// Host resources retained by the controller.
    pub const fn resources(&self) -> Resources {
        self.held
    }
    /// Provider request interrupted before its result was observed.
    pub fn pending(&self) -> Option<Request> {
        self.next.as_ref().and_then(|p| p.pending)
    }
    /// Reconcile a cancelled provider operation. Pass `true` only when
    /// the provider completed the entire request. If rejected, the
    /// same request will be attempted again at resume.
    pub fn resolve(&mut self, request: Request, accepted: bool) -> Result<()> {
        let plan = self.next.as_mut().ok_or(Invalid::State)?;
        if plan.pending != Some(request) {
            return Err(Invalid::Pending.into());
        }
        if accepted {
            self.held.commit(request);
            if request == Request::Function(Function::Contain) {
                self.lost = false;
            }
            plan.advance();
        }
        plan.pending = None;
        Ok(())
    }
    /// Whether runtime wake or recovery will request L1 substates.
    /// [`Self::resources`] reports the currently applied setting. The
    /// initial ROM and boot sequences leave L1 disabled.
    pub const fn l1_allowed(&self) -> bool {
        !self.runtime.inhibit_l1 && !self.cfg.flags.contains(Flags::NO_L1)
    }
    // Only after quiescing the caller-side dispatcher or finishing a
    // transition. Keep committed grants and power for crash recovery.
    pub(crate) fn crash(&mut self, h: &(impl Diag + ?Sized)) {
        self.runtime.reset();
        self.next = None;
        enter(h, &mut self.state, State::Crashed);
    }
    /// Record host link failure. Mask endpoint delivery before this
    /// operation. The latest snapshot and grants stay reserved.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Online || self.runtime.suspended {
            return Err(Invalid::State.into());
        }
        self.runtime.invalidate();
        self.lost = true;
        enter(h, &mut self.state, State::Lost);
        Ok(())
    }
    /// Clear software state after *external* isolation, resource
    /// release, GPIO shutdown and message cancellation. No I/O.
    pub fn release_removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.next = None;
        self.runtime.reset();
        self.partial = false;
        self.lost = false;
        self.held = Resources::default();
        self.settling = wait::Delay::new();
        enter(h, &mut self.state, State::Stopped);
    }
}
