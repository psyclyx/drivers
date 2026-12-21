//! Caller-serialized ownership of one dynamic CoreSight link.
use crate::{
    Fault, Invalid, Result, Unsupported,
    error::access,
    regs::{FUNNEL_FUNCTL, FUNNEL_PRICTL, REPLICATOR_IDFILTER0, REPLICATOR_IDFILTER1},
    wire::{self, Funnel, Routes},
};
use coresight::{Component, checked, read};
use hw::{AmbaId, Barrier, Diag, Mmio, lifecycle::enter};

/// AMBA identification source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Identity {
    /// Read peripheral and component identity registers.
    Probe,
    /// Use a firmware-supplied AMBA peripheral identity.
    Firmware(AmbaId),
    /// Dynamic replicator matched by a platform resource without AMBA ID registers.
    Platform,
}

/// One link layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Config {
    /// Merge up to eight inputs.
    Funnel(Funnel),
    /// Duplicate one input onto either or both outputs.
    Replicator,
}

impl Config {
    fn mask(self) -> u8 {
        match self {
            Self::Funnel(f) => f.inputs,
            Self::Replicator => 3,
        }
    }
    fn retained(self) -> u8 {
        match self {
            Self::Funnel(f) => f.retained,
            Self::Replicator => 0,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Acquiring the link and preparing its controls.
    Starting,
    /// Port references can change.
    Running,
    /// References retained and physical outputs closed.
    Suspended,
    /// Quiesce upstream sources and retry stop.
    Failed,
    /// Released and no references retained.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Suspended => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// A single programmable funnel or replicator.
pub struct Controller<M> {
    link: Component<M>,
    cfg: Config,
    identity: Identity,
    state: State,
    routes: Routes,
}
impl<M: Mmio> Controller<M> {
    /// Bind a PrimeCell and validate configuration. No register access.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        Self::with_identity(regs, cfg, Identity::Probe)
    }
    /// Use an explicit firmware identification method. Only the
    /// platform replicator binding can omit the peripheral identity.
    pub fn with_identity(regs: M, cfg: Config, identity: Identity) -> Result<Self> {
        if let Config::Funnel(f) = cfg {
            f.priorities()?;
            if identity == Identity::Platform {
                return Err(Invalid::Config.into());
            }
        }
        Ok(Self {
            link: Component::new(regs),
            cfg,
            identity,
            state: State::Attached,
            routes: Routes::new(cfg.mask())?,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current software paths. Inspect availability through [`Self::state`].
    pub const fn routes(&self) -> &Routes {
        &self.routes
    }
    /// Active physical ports when running, including retained inputs.
    pub fn enabled(&self) -> Option<u8> {
        (self.state == State::Running).then(|| self.routes.enabled() | self.cfg.retained())
    }
    /// Claim an idle trace fabric, close all ports and configure the
    /// requested timing and retained inputs before enabling sources.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.open(h)
    }
    /// Restore the retained port bitmap after power or clock loss.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.open(h)
    }
    fn open(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let r = self.configure(h);
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    fn configure(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let pid = match self.identity {
            Identity::Probe => Some(AmbaId::identify(self.link.regs())?),
            Identity::Firmware(id) => Some(id),
            Identity::Platform => None,
        };
        if pid.is_some_and(|id| !wire::matches(id, matches!(self.cfg, Config::Funnel(_)))) {
            return Err(Unsupported::Identity.into());
        }
        self.link.claim(h).map_err(access)?;
        let guard = self.link.access(h).map_err(access)?;
        let m = guard.regs();
        let enabled = self.cfg.retained() | self.routes.enabled();
        match self.cfg {
            Config::Funnel(f) => {
                // SoC-600 PRIORITYCONTROL rejects writes with a live port.
                let ctrl = read(m, FUNNEL_FUNCTL).map_err(access)?;
                let closed = (ctrl & !0xfff) | (u32::from(f.hold) << 8);
                checked(m, FUNNEL_FUNCTL, closed, 0xfff).map_err(access)?;
                checked(m, FUNNEL_PRICTL, f.priorities()?, 0x00ff_ffff).map_err(access)?;
                if enabled != 0 {
                    checked(m, FUNNEL_FUNCTL, closed | u32::from(enabled), 0xfff)
                        .map_err(access)?;
                }
            }
            Config::Replicator => {
                // linux: dynamic_replicator_reset. Restore both filters
                // even on implementations that reset to pass-through.
                filters(m, 0)?;
                if enabled != 0 {
                    filters(m, enabled)?;
                }
            }
        }
        guard.verify().map_err(access)
    }
    /// Add one path reference to an input (funnel) or output
    /// (replicator). Repeated users share the programmed route.
    pub fn acquire(&mut self, h: &(impl Barrier + Diag + ?Sized), port: u8) -> Result<()> {
        self.change(h, port, true)
    }
    /// Release a reference. The last user closes an unpinned port.
    pub fn release(&mut self, h: &(impl Barrier + Diag + ?Sized), port: u8) -> Result<()> {
        self.change(h, port, false)
    }
    fn change(&mut self, h: &(impl Barrier + Diag + ?Sized), port: u8, add: bool) -> Result<()> {
        let current = self.enabled().ok_or(Invalid::State)?;
        let mut routes = self.routes;
        if add {
            routes.acquire(port)?;
        } else {
            routes.release(port)?;
        }
        let next = routes.enabled() | self.cfg.retained();
        if current != next
            && let Err(e) = self.switch(h, current, next)
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.routes = routes;
        Ok(())
    }
    fn switch(&mut self, h: &(impl Barrier + ?Sized), current: u8, next: u8) -> Result<()> {
        let guard = self.link.access(h).map_err(access)?;
        let m = guard.regs();
        match self.cfg {
            Config::Funnel(f) => {
                let ctrl = read(m, FUNNEL_FUNCTL).map_err(access)?;
                if ctrl & 0xfff != (u32::from(current) | (u32::from(f.hold) << 8)) {
                    return Err(Fault::Context.into());
                }
                checked(m, FUNNEL_FUNCTL, (ctrl & !0xff) | u32::from(next), 0xfff)
                    .map_err(access)?;
            }
            Config::Replicator => {
                let active = [
                    read(m, REPLICATOR_IDFILTER0).map_err(access)? & 0xff,
                    read(m, REPLICATOR_IDFILTER1).map_err(access)? & 0xff,
                ];
                if active != wire::filters(current) {
                    return Err(Fault::Context.into());
                }
                filters(m, next)?;
            }
        }
        guard.verify().map_err(access)
    }
    /// Close physical ports but retain software references. Disable the
    /// attached sources before suspending.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.close(h, State::Suspended)
    }
    /// Close all paths after quiescing sources. A failed close can be
    /// retried. Successful stop forgets all references.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.close(h, State::Stopped)?;
        self.routes = Routes::new(self.cfg.mask())?;
        Ok(())
    }
    fn close(&mut self, h: &(impl Barrier + Diag + ?Sized), state: State) -> Result<()> {
        let result = self.disable(h);
        enter(
            h,
            &mut self.state,
            if result.is_ok() { state } else { State::Failed },
        );
        result
    }
    fn disable(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        // A failed claim precedes programming. A failed disclaimer follows
        // quiescence. In both cases only the claim itself may need cleanup.
        if self.link.confirmed() {
            let guard = self.link.access(h).map_err(access)?;
            let m = guard.regs();
            match self.cfg {
                Config::Funnel(_) => {
                    let ctrl = read(m, FUNNEL_FUNCTL).map_err(access)?;
                    checked(m, FUNNEL_FUNCTL, ctrl & !0xff, 0xff).map_err(access)?;
                }
                Config::Replicator => filters(m, 0)?,
            }
            guard.verify().map_err(access)?;
        }
        self.link.release(h).map_err(access)
    }
}
fn filters(m: &impl Mmio, enabled: u8) -> Result<()> {
    let [first, second] = wire::filters(enabled);
    checked(m, REPLICATOR_IDFILTER0, first, 0xff).map_err(access)?;
    checked(m, REPLICATOR_IDFILTER1, second, 0xff).map_err(access)
}
