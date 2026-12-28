//! Block lifecycle, consumer votes and resets.
use crate::{
    Block, Error, Inputs, Invalid, Power, Rail, Result,
    State::Running,
    Timeouts, Unsupported,
    hardware::Hardware,
    plan::{Mask, Plan},
    transition::drive,
    tree::{Branch, Frequency, Kind, Layout, Mode},
};
use clock::{Demand, Provider};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait::Delay};
/// Clock provider wiring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Clock controller.
    pub block: Block,
    /// External rates.
    pub inputs: Inputs,
    /// Adopt bootloader-enabled PLLs and branches until sync.
    pub adopt: bool,
    /// Clock deadlines.
    pub timeouts: Timeouts,
}

impl Config {
    /// Standard timeouts of the block's kernel and firmware handoff.
    pub const fn new(block: Block, inputs: Inputs) -> Self {
        Self {
            block,
            inputs,
            adopt: true,
            timeouts: if block.profile().canoe {
                Timeouts::CANOE
            } else {
                Timeouts::LINUX
            },
        }
    }
}
/// One logical clock replacement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edit {
    /// Provider binding.
    pub id: u16,
    /// New state.
    pub demand: Demand,
}

/// What a branch keeps powered in the logic it feeds while that logic is
/// idle. The graphics driver holds both on GX_GFX3D while it runs, or the
/// GMEM contents are lost between draws, and drops both before it powers
/// the shader block down.
/// linux: a6xx_clk_set_options() with CLKFLAG_RETAIN_PERIPH and
/// CLKFLAG_RETAIN_MEM.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Retention {
    /// Periphery of the memories.
    pub periph: bool,
    /// Memory arrays.
    pub mem: bool,
}
impl Retention {
    /// Keep both.
    pub const ON: Self = Self {
        periph: true,
        mem: true,
    };
    /// Let both collapse.
    pub const OFF: Self = Self {
        periph: false,
        mem: false,
    };
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register access.
    Attached,
    /// Initializing and adopting boot votes.
    Starting,
    /// Serving requests.
    Running,
    /// Holding a block reset until its minimum assertion interval ends.
    Resetting,
    /// Changing voltage or muxes.
    Changing,
    /// Parking unprotected clocks.
    Stopping,
    /// Retaining critical and protected gates.
    Stopped,
    /// Replay required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Resetting => Reset,
        Changing => Configured,
        Stopping => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One hardware block. Active and proposed plans live in the controller
/// to keep the asynchronous transition storage independent of tree size.
pub struct Controller<M> {
    hw: Hardware<M>,
    inputs: Inputs,
    adopt: bool,
    protected: Mask,
    firmware: Mask,
    held: bool,
    state: State,
    active: Plan,
    proposed: Plan,
    live: bool,
    pending: bool,
    resetting: Option<u16>,
}
impl<M: Mmio> Controller<M> {
    /// Construct without touching hardware.
    pub fn new(mmio: M, cfg: Config) -> Self {
        let mut protected = Mask::default();
        for d in cfg.block.clocks() {
            if let Kind::Branch(g) = d.kind
                && g.critical
            {
                protected.set(d.id);
            }
        }
        Self {
            hw: Hardware {
                regs: mmio,
                block: cfg.block,
                t: cfg.timeouts,
                settling: Delay::new(),
            },
            inputs: cfg.inputs,
            adopt: cfg.adopt,
            protected,
            firmware: Mask::default(),
            held: false,
            state: State::Attached,
            active: Plan::OFF,
            proposed: Plan::OFF,
            live: false,
            pending: false,
            resetting: None,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Mark a gate required for platform operation. Call before start,
    /// for example on the serial controller used for regulator access.
    pub fn protect(&mut self, id: u16) -> Result<()> {
        if self.state != State::Attached
            || !matches!(self.hw.block.clock(id)?.kind, Kind::Branch(_))
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.protected.set(id);
        Ok(())
    }
    /// Current voltage minimum for one rail.
    pub const fn level(&self, r: Rail) -> u16 {
        self.active.levels[r as usize]
    }
    /// Last committed direct demand, excluding derived parent requests.
    pub fn requested(&self, id: u16) -> Result<Demand> {
        self.hw.block.clock(id)?;
        Ok(self.active.demand(id))
    }
    /// Effective enabled state, including inherited and protected requests.
    pub fn enabled(&self, id: u16) -> Result<bool> {
        self.hw.block.clock(id)?;
        Ok(self.active.rate(id) != 0)
    }
    /// Nominal committed rate in hertz, or None for gate-only and off clocks.
    pub fn target(&self, id: u16) -> Result<Option<u32>> {
        self.hw.block.clock(id)?;
        let rate = self.active.rate(id);
        Ok((rate > 1).then_some(rate))
    }
    fn ready(&self) -> Result<()> {
        if self.state == Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Read live divider, mux, DFS and PLL settings. A gated clock may still
    /// have a configured rate.
    pub fn rate(&self, id: u16) -> Result<u32> {
        self.ready()?;
        self.hw.rate(id, self.inputs)
    }
    /// Return the selected DFS index to program into SE_GENI_CLK_SEL.
    /// The serial engine owns the final level selection.
    pub fn dfs_index(&self, root: u16) -> Result<Option<u8>> {
        self.ready()?;
        let Kind::Root(r) = self.hw.block.clock(root)?.kind else {
            return Err(Error::Invalid(Invalid::Clock(root)));
        };
        Ok(self.active.setting(r).dfs)
    }
    /// Read a specific serial-engine DFS frequency.
    pub fn dfs_level(&self, root: u16, index: u8) -> Result<Frequency> {
        self.ready()?;
        let Kind::Root(r) = self.hw.block.clock(root)?.kind else {
            return Err(Error::Invalid(Invalid::Clock(root)));
        };
        if self.hw.dfs(r)?.is_none() {
            return Err(Error::Unsupported(Unsupported::Dfs));
        }
        self.hw.frequency(r, self.inputs, Some(index))
    }
    /// Replace external reference rates while affected roots are disabled.
    pub fn set_inputs(&mut self, inputs: Inputs) -> Result<()> {
        self.ready()?;
        for d in self.hw.block.clocks() {
            if let Kind::Root(r) = d.kind
                && self.active.rate(d.id) != 0
                && let crate::tree::Source::Input(input) = r.parent(self.active.setting(r).f.sel)?
                && self.inputs.rate(input)? != inputs.rate(input)?
            {
                return Err(Error::Invalid(Invalid::Conflict));
            }
        }
        self.inputs = inputs;
        Ok(())
    }
    fn capture(&mut self) -> Result<()> {
        self.firmware = Mask::default();
        if self.adopt {
            for d in self.hw.block.clocks() {
                if self.hw.block.managed(d.id) {
                    continue;
                }
                let enabled = match d.kind {
                    Kind::Branch(g) => self.hw.branch_enabled(g)?,
                    Kind::Pll(p) => self.hw.pll_enabled(p)?,
                    _ => false,
                };
                if enabled {
                    self.firmware.set(d.id);
                }
            }
        }
        self.held = self.adopt;
        Ok(())
    }
    fn init(&self) -> Result<()> {
        for d in self.hw.block.clocks() {
            if let Kind::Pll(p) = d.kind {
                self.hw.init(p)?;
            }
        }
        for &poke in self.hw.block.probe() {
            self.hw.poke(poke)?;
        }
        if self.hw.block == Block::Gpucc {
            self.hw.probe_word()?;
        }
        // GCC_DISP_GPLL0_CDIVR defaults to half rate at probe.
        if self.hw.block == Block::Gcc {
            let id = crate::gcc::GCC_DISP_GPLL0_CLK_SRC;
            if let Kind::Divider(div) = self.hw.block.clock(id)?.kind
                && self.hw.divisor(div)? == 1
                && !self
                    .firmware
                    .contains(crate::gcc::GCC_DISP_GPLL0_DIV_CLK_SRC)
            {
                self.hw.divide(div, 2)?;
            }
        }
        Ok(())
    }
    /// The one part of initialization that waits.
    async fn calibrate<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        for d in self.hw.block.clocks() {
            if let Kind::Pll(p) = d.kind
                && let Layout::Pongo(trim) = p.layout
            {
                self.hw.calibrate(h, p, trim).await?;
            }
        }
        Ok(())
    }
    fn prepare(&mut self, edits: &[Edit], held: bool, clear: bool) -> Result<()> {
        self.proposed.choices = self.active.choices;
        self.arrange(edits, held, clear)
    }
    fn arrange(&mut self, edits: &[Edit], held: bool, clear: bool) -> Result<()> {
        if clear {
            self.proposed.clients.fill(0);
        } else {
            self.proposed.clients = self.active.clients;
        }
        self.proposed.edit(&self.hw, edits)?;
        let mask = if held {
            self.protected.combine(self.firmware)
        } else {
            self.protected
        };
        self.proposed
            .resolve(&self.hw, self.inputs, &self.active, mask)
    }
    async fn commit<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        during: State,
    ) -> Result<()> {
        // A cancelled retention write may still be settling.
        self.hw.settling.finish(h).await;
        self.pending = true;
        enter(h, &mut self.state, during);
        if let Err(e) = drive(&mut self.hw, power, h, &self.active, &self.proposed, false).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        core::mem::swap(&mut self.active, &mut self.proposed);
        self.pending = false;
        self.live = true;
        enter(
            h,
            &mut self.state,
            if during == State::Stopping {
                State::Stopped
            } else {
                Running
            },
        );
        Ok(())
    }
    /// Initialize local PLL trim, protect critical branches and take over
    /// firmware enables. Do not release boot votes until clients attach.
    pub async fn start<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.live = false;
        self.capture()?;
        self.initialize(power, h).await
    }
    async fn initialize<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let mut ready = self.init();
        if ready.is_ok() {
            ready = self.calibrate(h).await;
        }
        if let Err(e) = ready.and_then(|()| self.prepare(&[], self.held, false)) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.commit(power, h, State::Starting).await
    }
    /// Commit a batch of logical demands in one dependency transition.
    pub async fn apply<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        edits: &[Edit],
    ) -> Result<()> {
        self.ready()?;
        self.prepare(edits, self.held, false)?;
        self.commit(power, h, State::Changing).await
    }
    /// Change one binding.
    pub async fn set<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> Result<()> {
        self.apply(power, h, &[Edit { id, demand }]).await
    }
    /// Choose the input of a plain mux or of a byte, pixel or DisplayPort
    /// root by its mux value. A plain mux turns at once even while idle, a
    /// root when it is next enabled. Without a choice both keep what the
    /// hardware selects. The new source must be running if the clock is.
    /// linux: clk_set_parent().
    pub async fn select<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        id: u16,
        sel: u8,
    ) -> Result<()> {
        self.ready()?;
        let (slot, known) = match self.hw.block.clock(id)?.kind {
            Kind::Mux(s) => (s.slot, s.parent(sel)),
            Kind::Root(r) if r.mode != Mode::Table => (r.slot, r.parent(sel)),
            _ => return Err(Error::Invalid(Invalid::Clock(id))),
        };
        known.map_err(|_| Error::Invalid(Invalid::Config))?;
        self.proposed.choices = self.active.choices;
        self.proposed.choices[usize::from(slot)] = sel;
        self.arrange(&[], self.held, false)?;
        self.commit(power, h, State::Changing).await
    }
    /// Release unclaimed firmware enables, retaining independent requests.
    pub async fn sync<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        self.prepare(&[], false, false)?;
        self.commit(power, h, State::Changing).await?;
        self.held = false;
        Ok(())
    }
    /// Set high time for an enabled MND root. The hardware clamps the
    /// requested ratio to the legal count interval.
    pub async fn duty<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        id: u16,
        high: u16,
        total: u16,
    ) -> Result<()> {
        self.ready()?;
        let Kind::Root(r) = self.hw.block.clock(id)?.kind else {
            return Err(Error::Unsupported(Unsupported::Duty));
        };
        let current = self.active.setting(r);
        if current.dfs.is_some() || r.counters(current.f, high, total)?.is_none() {
            return Err(Error::Unsupported(Unsupported::Duty));
        }
        self.prepare(&[], self.held, false)?;
        self.proposed.settings[usize::from(r.slot)].duty = (high, total);
        self.commit(power, h, State::Changing).await
    }
    /// Restore committed demands after a failed or cancelled update, or
    /// after power loss. An interrupted startup retries initialization.
    pub async fn restore<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
    ) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        if let Some(id) = self.resetting {
            self.release_reset(h, id).await?;
        } else {
            self.hw.settling.finish(h).await;
        }
        if !self.live {
            return self.initialize(power, h).await;
        }
        enter(h, &mut self.state, State::Changing);
        let prior = if self.pending {
            &self.proposed
        } else {
            &self.active
        };
        let mut result = self.init();
        if result.is_ok() {
            result = self.calibrate(h).await;
        }
        if result.is_ok() {
            result = drive(&mut self.hw, power, h, prior, &self.active, true).await;
        }
        if result.is_ok() {
            self.pending = false;
        }
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Choose what one branch retains. This neither votes for the clock
    /// nor replays after power loss: the owner of the powered logic sets
    /// it again on each power up. If cancelled, repeat the call. The next
    /// change of any kind waits out an interrupted settle time.
    ///
    /// A branch need not implement both bits, so this reports success once
    /// the writes are flushed. [`Self::retention`] tells what they left.
    /// linux: clk_branch2_set_flags().
    pub async fn set_retention<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: u16,
        want: Retention,
    ) -> Result<()> {
        self.ready()?;
        let gate = self.gate(id)?;
        self.hw.retain(h, gate, want).await
    }
    /// Read what one branch retains.
    pub fn retention(&self, id: u16) -> Result<Retention> {
        self.ready()?;
        self.hw.retained(self.gate(id)?)
    }
    // Retention lives in a branch's own control word. Shared vote words
    // have no such bits.
    fn gate(&self, id: u16) -> Result<Branch> {
        match self.hw.block.clock(id)?.kind {
            Kind::Branch(gate) => Ok(gate),
            _ => Err(Error::Invalid(Invalid::Clock(id))),
        }
    }
    /// Assert or deassert one block reset, flushing the write.
    pub fn reset(&mut self, id: u16, asserted: bool) -> Result<()> {
        self.ready()?;
        self.hw.reset(id, asserted)
    }
    /// A block reset awaiting release or recovery.
    pub const fn pending_reset(&self) -> Option<u16> {
        self.resetting
    }
    async fn release_reset(&mut self, h: &(impl Sleep + Diag + ?Sized), id: u16) -> Result<()> {
        self.hw.settling.finish(h).await;
        self.hw.reset(id, false)?;
        self.resetting = None;
        enter(h, &mut self.state, Running);
        Ok(())
    }
    /// Pulse a block reset. After cancellation, repeat this call with
    /// the same ID to finish the pulse. Use [Self::restore] after an
    /// unconfirmed assertion. Keep the clock and parent supplies live.
    pub async fn pulse(&mut self, h: &(impl Sleep + Diag + ?Sized), id: u16) -> Result<()> {
        if self.state == State::Resetting && self.resetting == Some(id) {
            return self.release_reset(h, id).await;
        }
        self.ready()?;
        self.hw.request_reset(id, true)?;
        self.resetting = Some(id);
        let result = self.hw.confirm_reset(id, true);
        self.hw.settling.arm(h.now(), self.hw.t.reset);
        if let Err(error) = result {
            enter(h, &mut self.state, State::Failed);
            return Err(error);
        }
        enter(h, &mut self.state, State::Resetting);
        self.release_reset(h, id).await
    }
    /// Drop all ordinary requests. The supply slots must remain valid
    /// while protected and critical hardware is still in use.
    pub async fn stop<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        self.prepare(&[], false, true)?;
        self.commit(power, h, State::Stopping).await?;
        self.held = false;
        Ok(())
    }
}
impl<M: Mmio, P: Power + ?Sized> Provider<P> for Controller<M> {
    type Id = u16;
    type Error = Error;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut P,
        h: &H,
        id: u16,
        demand: Demand,
    ) -> impl core::future::Future<Output = Result<()>> {
        self.set(power, h, id, demand)
    }
}
