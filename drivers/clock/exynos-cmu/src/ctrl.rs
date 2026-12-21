//! Clock ownership, boot handoff, provider votes and shutdown.
use crate::{
    Address, Clock, Cmu, Demand, Error, Fault, Invalid, Provider, Result, Unsupported,
    change::Changes,
    id,
    regs::{ATCLK_REQ, CLOCK_REQ, ENABLE, IGNORE_FORCE_PM_EN, QCH_CON},
    tree::{Output, Source},
    wire::Channel,
};
use hw::{Bound, Diag, Mmio, Sleep, lifecycle::enter, time::us};
use syscon::Syscon;
/// Mapped register window.
pub struct Bank<M> {
    unit: Cmu,
    mmio: M,
}
impl<M> Bank<M> {
    /// The mapped length must cover the highest register used in this unit.
    pub fn new(unit: Cmu, mmio: M, bytes: usize) -> Result<Self> {
        if bytes < unit.bytes() {
            return Err(Invalid::Config.into());
        }
        Ok(Self { unit, mmio })
    }
    /// Return the window after all users release it.
    pub fn into_inner(self) -> M {
        self.mmio
    }
}
/// Clock update deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for a divider or selector to leave BUSY.
    pub update: Bound,
}
impl Timeouts {
    /// linux: ra_set_div_mux and ra_wait_done.
    pub const LINUX: Self = Self {
        update: Bound::new(us(100), us(1)),
    };
}
/// Input clocks and Q-channel behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Oscillator and integer PLL reference in Hz.
    pub oscillator: u32,
    /// Separate TCXO input in Hz.
    pub tcxo: u32,
    /// Set IGNORE_FORCE_PM_EN for manually controlled camera gates.
    pub ignore_force: bool,
    /// Update deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// zuma_cal_data_init, clk-zuma.c and cmucal-node.c.
    pub const LINUX: Self = Self {
        oscillator: 24_576_000,
        tcxo: 26_000_000,
        ignore_force: true,
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No accesses yet.
    Attached,
    /// Taking over camera Q-channels.
    Starting,
    /// Accepting requests.
    Running,
    /// Register update in progress.
    Changing,
    /// Uncommitted change requires recovery.
    Failed,
    /// Restoring inherited Q-channel modes.
    Stopping,
    /// Released to firmware.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Configured,
        Failed => Failed,
        Stopping => Configured,
        Stopped => Stopped,
    }
}
/// One owner of the selected CMU banks and their shared output state.
pub struct Controller<'a, M> {
    banks: &'a [Bank<M>],
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) pending: Changes,
    active: [u64; id::ALL.len().div_ceil(64)],
    inherited: Option<[u8; 8]>,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Check the bank list and rates without touching hardware.
    pub fn new(banks: &'a [Bank<M>], cfg: Config) -> Result<Self> {
        if cfg.oscillator == 0 || cfg.tcxo == 0 {
            return Err(Invalid::Config.into());
        }
        let mut seen = 0u32;
        for b in banks {
            let bit = 1u32 << b.unit as u8;
            if seen & bit != 0 {
                return Err(Invalid::Config.into());
            }
            seen |= bit;
        }
        Ok(Self {
            banks,
            cfg,
            state: State::Attached,
            pending: Changes::default(),
            active: [0; id::ALL.len().div_ceil(64)],
            inherited: None,
        })
    }
    pub(crate) fn mmio(&self, unit: Cmu) -> Result<&M> {
        self.banks
            .iter()
            .find(|b| b.unit == unit)
            .map(|b| &b.mmio)
            .ok_or(Unsupported::Unit(unit).into())
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    pub(crate) fn ready(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// True for a committed software vote. Hardware automatic gating
    /// can still stop an unused clock.
    pub fn requested(&self, id: Clock) -> bool {
        self.active[id.0 as usize / 64] & (1u64 << (id.0 % 64)) != 0
    }
    fn held_by_others(&self, parent: Clock, except: Clock) -> bool {
        id::ALL.iter().any(|&id| {
            id != except && self.requested(id) && (id == parent || id.parent() == Some(parent))
        })
    }
    fn camera(i: usize) -> Address {
        Address {
            unit: Cmu::Top,
            reg: QCH_CON.at(1 + i, 4),
        }
    }
    fn gate_mask(&self) -> u32 {
        ENABLE
            | CLOCK_REQ
            | if self.cfg.ignore_force {
                IGNORE_FORCE_PM_EN
            } else {
                0
            }
    }
    fn camera_modes(&self, modes: [u8; 8]) -> Result<()> {
        let mask = self.gate_mask();
        let m = self.mmio(Cmu::Top)?;
        for (i, bits) in modes.into_iter().enumerate() {
            let a = Self::camera(i);
            let old = self.word(a)?;
            let new = syscon::merge(old, mask, u32::from(bits));
            if old != new {
                m.write(a.reg, new);
                if self.word(a)? & mask != new & mask {
                    return Err(Fault::Verify.into());
                }
            }
        }
        Ok(())
    }
    /// Hand off the eight manually controlled camera clocks, if TOP
    /// was supplied. Leave all other hardware gates as firmware set them.
    /// Retry after a failed readback to finish the same handoff.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Starting
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        if self.banks.iter().any(|b| b.unit == Cmu::Top) {
            if self.inherited.is_none() {
                let mut modes = [0; 8];
                for (i, b) in modes.iter_mut().enumerate() {
                    *b = (self.word(Self::camera(i))? & self.gate_mask()) as u8;
                }
                self.inherited = Some(modes);
            }
            self.camera_modes([IGNORE_FORCE_PM_EN as u8; 8])?;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Restore the inherited manual gate modes after all votes are
    /// released. An interrupted handoff may also be abandoned here.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(
            self.state,
            State::Running | State::Starting | State::Stopping
        ) {
            return Err(Invalid::State.into());
        }
        if self.active.iter().any(|&v| v != 0) {
            return Err(Invalid::Active.into());
        }
        enter(h, &mut self.state, State::Stopping);
        if let Some(modes) = self.inherited {
            self.camera_modes(modes)?;
            self.inherited = None;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Read a Q-channel without disturbing automatic gating.
    pub fn channel(&self, id: Clock) -> Result<Channel> {
        self.ready()?;
        let Output::Qch(a, ..) = id.output() else {
            return Err(Unsupported::Control.into());
        };
        Ok(Channel::decode(self.word(a)?))
    }

    /// Set a programmable clock using Linux rounding without changing
    /// the provider vote. Returns the selected rate in Hz.
    pub async fn set_rate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Clock,
        hz: u64,
    ) -> Result<u64> {
        if self.held_by_others(id, id) {
            return Err(Invalid::Active.into());
        }
        let choice = self.choose(id, hz, false)?;
        let edits = self.plan(choice)?;
        self.commit(&mut (), h, edits).await?;
        Ok(choice.hz)
    }
    /// Explicit source selection for an unclaimed mux or a TOP output
    /// with its own dedicated upstream selector. Quiesce consumers first.
    pub async fn set_parent<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Clock,
        index: u8,
    ) -> Result<()> {
        self.ready()?;
        if self.requested(id) || self.held_by_others(id, id) {
            return Err(Invalid::Active.into());
        }
        match id.output() {
            Output::Auto(Source::Mux(..)) | Output::Select(_) | Output::User(_) => {}
            Output::Divide(Source::Div(c, _)) if c.address.unit == Cmu::Top => {}
            _ => return Err(Unsupported::Control.into()),
        }
        let (c, _) = self.selector(id)?;
        let edits = self.select(c, u32::from(index))?;
        self.commit(&mut (), h, edits).await
    }
    fn gate(&self, p: &impl Syscon, id: Clock, on: bool, minimum: Option<u64>) -> Result<Changes> {
        if let Some(a) = id.address() {
            self.mmio(a.unit)?;
        }
        let parent = id.parent().unwrap_or(id);
        if let Output::User(Source::Mux(c, ps)) = parent.output() {
            let wanted = on || self.held_by_others(parent, id);
            if let Some(hz) = minimum
                && self.source_rate(ps[1])? < hz
            {
                return Err(Unsupported::Rate.into());
            }
            return self.select(*c, u32::from(wanted));
        }
        if let Some(hz) = minimum {
            let choice = self.choose(id, hz, true)?;
            if !matches!(id.output(), Output::Pad(_) | Output::Qactive(..)) {
                return self.plan(choice);
            }
        }
        match id.output() {
            Output::Qch(a, _, true) => Ok(Changes::gate(a, self.word(a)?, CLOCK_REQ, on)),
            // linux: cal_vclk_qactive_enable/disable. The parent determines
            // the rate. Only the request bit belongs to this clock.
            Output::Qactive(a, _) => Ok(Changes::gate(a, self.word(a)?, ATCLK_REQ, on)),
            Output::Pad(index) => Changes::pad(p, index, on),
            // linux: cal_vclk_enable, VCLK_GATE without QCH_DIS is
            // left under hardware control. Dividers retain their rate.
            _ => Ok(Changes::default()),
        }
    }
}
impl<M: Mmio, P: Syscon> Provider<P> for Controller<'_, M> {
    type Id = Clock;
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        id: Clock,
        demand: Demand,
    ) -> Result<()> {
        self.ready()?;
        if !demand.valid() {
            return Err(Invalid::Rate.into());
        }
        let on = demand != Demand::Off;
        if !on && !self.requested(id) {
            return Ok(());
        }
        let minimum = if let Demand::Rate(hz) = demand {
            Some(hz)
        } else {
            None
        };
        let edits = self.gate(p, id, on, minimum)?;
        self.commit(p, h, edits).await?;
        let mask = 1u64 << (id.0 % 64);
        let word = &mut self.active[id.0 as usize / 64];
        if on {
            *word |= mask;
        } else {
            *word &= !mask;
        }
        Ok(())
    }
}
