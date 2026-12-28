//! Settings, resource requests and lifetime.
//! linux: `pci-msm.c` msm_pcie_enable, msm_pcie_disable,
//! msm_pcie_pm_suspend and msm_pcie_core_phy_reset.
use crate::{
    Error, Fault, Invalid, LinkSpeed, LinkState, LinkStatus, Performance, PhySequence, Result,
    Sequencer, StreamEntry, Threshold, Wait, bus,
    regs::{dbi as d, elbi as e, parf as p, phy},
    wire::StreamTable,
};
use core::time::Duration;
use hw::{
    Diag, Mmio, Reg, Register, Sleep,
    lifecycle::{Votes, enter},
    mmio::Access,
    time::{ms, us},
    wait::{self, Bound, delay},
};

pub(crate) fn read<T: Access + Register>(m: &impl Mmio, reg: Reg<T>) -> Result<T> {
    let value = m.read(reg);
    if value.is_all_ones() {
        return Err(Error::Gone);
    }
    Ok(value)
}
pub(crate) fn modify<T: Access + Register>(
    m: &impl Mmio,
    reg: Reg<T>,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    m.write(reg, f(read(m, reg)?));
    // linux: msm_pcie_write_mask reads back to push the write out.
    read(m, reg)?;
    Ok(())
}

/// Resource with a held state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Active pin states. Without it, the sleep states.
    Pins,
    /// The PHY's power domain.
    Domain,
    /// CLKREQ# wakes the state manager while the system sleeps.
    ClkreqWake,
}
/// Reset line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    /// Controller.
    Core,
    /// PHY.
    Phy,
    /// PERST# to the endpoint.
    Endpoint,
}
/// One request to the platform. Make each idempotent and finish it before
/// answering. Return false only if nothing changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Hold or release a resource.
    Hold(Resource, bool),
    /// Assert (true) or release a reset line.
    Reset(Reset, bool),
    /// Vote for clocks, rails and interconnect.
    Performance(Performance),
}

/// Hardware timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Controller and PHY reset pulse, and the time to leave it.
    pub reset: Duration,
    /// PERST# pulse, and the time before training.
    pub perst: Duration,
    /// PHY settling after its sequence.
    pub settle: Duration,
    /// PHY ready.
    pub phy: Bound,
    /// Training.
    pub link: Bound,
    /// Return to L0.
    pub active: Bound,
    /// Directed speed change.
    pub change: Bound,
    /// PME turn-off to L2.
    pub turn_off: Bound,
}
impl Timeouts {
    /// The vendor driver's values.
    pub const LINUX: Self = Self {
        reset: ms(1),
        perst: ms(1),
        settle: ms(1),
        phy: Bound::new(ms(10), ms(1)),
        link: Bound::new(ms(105), ms(5)),
        active: Bound::new(ms(100), us(100)),
        change: Bound::new(ms(100), ms(1)),
        turn_off: Bound::new(ms(100), ms(10)),
    };
    fn valid(&self) -> bool {
        [self.phy, self.link, self.active, self.change, self.turn_off]
            .into_iter()
            .all(Bound::is_paced)
    }
}

/// Equalization and transaction settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Equalization {
    /// Lane presets, `qcom,core-preset`.
    pub presets: u32,
    /// Presets the port may ask for, `qcom,eq-pset-req-vec`.
    pub requests: u16,
    /// Minimum time in phases 2 and 3, `qcom,eq-fmdc-t-min-phase23`.
    pub min_phase23: u8,
}
impl Equalization {
    /// The vendor driver's values without device tree properties, which
    /// is what the SM8850 port uses.
    pub const LINUX: Self = Self {
        presets: 0x5555_5555,
        requests: 0,
        min_phase23: 0,
    };
}

/// Settings for one root port.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// CPU physical base of the configuration aperture (`dm_core`).
    pub ecam: u64,
    /// CPU physical base of the translation registers (`iatu`).
    pub atu: u64,
    /// Highest bus number the aperture holds.
    pub last: u8,
    /// Fastest speed to train at.
    pub speed: LinkSpeed,
    /// Fastest speed with a performance level.
    pub scaled: LinkSpeed,
    /// Board PHY sequence.
    pub phy: PhySequence<'a>,
    /// Board state manager program.
    pub sequencer: Sequencer<'a>,
    /// Requester to stream map.
    pub streams: &'a [StreamEntry],
    /// Auxiliary clock in MHz.
    pub aux_mhz: u8,
    /// Idle time in an L1 substate before the state manager sleeps.
    pub idle: Duration,
    /// L1.2 entry threshold.
    pub threshold: Option<Threshold>,
    /// Endpoint power-up time before its reset ends.
    pub endpoint: Duration,
    /// Equalization.
    pub equalization: Equalization,
    /// Largest read request, as the 3-bit device control code.
    pub read_request: u8,
    /// Hardware waits.
    pub timeouts: Timeouts,
}
impl<'a> Config<'a> {
    /// The SM8850's port 0: Gen3, 20 MHz auxiliary clock, 5 ms idle time.
    #[must_use]
    pub const fn sm8850(phy: PhySequence<'a>, sequencer: Sequencer<'a>) -> Self {
        Self {
            ecam: 0x4_0000_0000,
            atu: 0x4_1000_0000,
            last: 255,
            speed: LinkSpeed::Gt8,
            scaled: LinkSpeed::Gt8,
            phy,
            sequencer,
            streams: &[
                StreamEntry {
                    requester: 0,
                    sid: 0,
                },
                StreamEntry {
                    requester: 0x100,
                    sid: 1,
                },
            ],
            aux_mhz: 20,
            idle: ms(5),
            threshold: Some(Threshold {
                scale: 2,
                value: 150,
            }),
            endpoint: ms(10),
            equalization: Equalization::LINUX,
            read_request: 5,
            timeouts: Timeouts::LINUX,
        }
    }
    pub(crate) const fn idle_ticks(&self) -> u128 {
        self.idle.as_micros() * self.aux_mhz as u128
    }
    fn validate(&self) -> Result<()> {
        if self.last == 0
            || !self.ecam.is_multiple_of(1 << 28)
            || self.ecam.checked_add(1 << 28).is_none()
            || !self.atu.is_multiple_of(4096)
        {
            return Err(Invalid::Ecam.into());
        }
        if self.speed > self.scaled
            || self.scaled > LinkSpeed::Gt16
            || self.read_request > 5
            || self.equalization.min_phase23 > 31
            || self.threshold.is_some_and(|t| !t.valid())
            || !self.timeouts.valid()
        {
            return Err(Invalid::Link.into());
        }
        if self.aux_mhz == 0 || self.idle_ticks() >= 1 << 31 {
            return Err(Invalid::Clock.into());
        }
        Ok(())
    }
}

/// Register mappings, each at its block's base.
#[derive(Debug, Clone)]
pub struct Windows<M> {
    /// Wrapper, 0x3000 bytes.
    pub parf: M,
    /// PHY, 0x2000 bytes.
    pub phy: M,
    /// Configuration aperture from bus 0, 1 MiB for each bus.
    pub ecam: M,
    /// External local bus interface.
    pub elbi: M,
    /// Translation registers.
    pub atu: M,
    /// State manager, 0x7000 bytes. Always powered.
    pub manager: M,
}

/// Controller lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No register access yet.
    Attached,
    /// Acquiring resources and resetting.
    Reset,
    /// Waiting for the link.
    Training,
    /// Ready for enumeration and traffic.
    Running,
    /// A speed change or hand-over is in progress.
    Changing,
    /// The state manager owns clocks and rails. No register access.
    Handed,
    /// Powering down.
    Stopping,
    /// Everything released.
    Stopped,
    /// Stop or recover before use.
    Failed,
}
hw::staged! {State{Attached=>Attached,Reset=>Reset,Training=>Configured,Running=>Running,
Changing=>Configured,Handed=>Stopped,Stopping=>Stopped,Stopped=>Stopped,Failed=>Failed,}}

/// One exclusive owner of a root port.
#[derive(Debug)]
pub struct Controller<'a, M> {
    pub(crate) w: Windows<M>,
    pub(crate) cfg: Config<'a>,
    pub(crate) streams: StreamTable,
    pub(crate) state: State,
    /// Clocks and rails are on.
    pub(crate) powered: bool,
    /// A reset line may be asserted, so registers may not answer.
    resetting: bool,
    /// The state manager may have been given the port.
    pub(crate) handed: bool,
    pub(crate) allowed: LinkState,
    pub(crate) blockers: u32,
    votes: Votes,
    performance: Option<Performance>,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Check settings and store the mappings. No hardware access.
    pub fn new(w: Windows<M>, cfg: Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            w,
            streams: StreamTable::new(cfg.streams)?,
            cfg,
            state: State::Attached,
            powered: false,
            resetting: true,
            handed: false,
            allowed: LinkState::NONE,
            blockers: 0,
            votes: Votes::new(),
            performance: None,
        })
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last confirmed performance request, `None` before the first one
    /// and after dropping one in flight.
    #[must_use]
    pub const fn performance(&self) -> Option<Performance> {
        self.performance
    }
    /// Give the mappings back after [`Self::stop`].
    pub fn into_inner(self) -> Windows<M> {
        self.w
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(crate) fn finish(
        &mut self,
        h: &(impl Diag + ?Sized),
        result: Result<()>,
        success: State,
    ) -> Result<()> {
        let to = if result.is_ok() {
            success
        } else {
            State::Failed
        };
        enter(h, &mut self.state, to);
        result
    }
    /// Negotiated speed and width.
    pub fn status(&self) -> Result<LinkStatus> {
        self.running()?;
        let status = read(&self.w.ecam, d::LINK_STATUS)?;
        let link = LinkStatus::decode(status);
        if !link.active {
            return Err(Fault::Down.into());
        }
        Ok(link)
    }
    pub(crate) async fn hold(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        let request = Request::Hold(resource, enable);
        if !self
            .votes
            .set(resource as u8, enable, async || op(request).await)
            .await
        {
            return Err(Fault::Resource { request }.into());
        }
        Ok(())
    }
    pub(crate) async fn reset(
        &self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        line: Reset,
        assert: bool,
    ) -> Result<()> {
        let request = Request::Reset(line, assert);
        if !op(request).await {
            return Err(Fault::Resource { request }.into());
        }
        Ok(())
    }
    pub(crate) async fn perform(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        level: Performance,
    ) -> Result<()> {
        if self.performance == Some(level) {
            return Ok(());
        }
        let request = Request::Performance(level);
        let old = self.performance.take();
        if !op(request).await {
            self.performance = old;
            return Err(Fault::Resource { request }.into());
        }
        self.performance = Some(level);
        Ok(())
    }
    /// Pulse the controller and PHY resets.
    pub(crate) async fn reset_core(
        &mut self,
        h: &(impl Sleep + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.resetting = true;
        self.reset(op, Reset::Core, true).await?;
        self.reset(op, Reset::Phy, true).await?;
        delay(h, self.cfg.timeouts.reset).await;
        self.reset(op, Reset::Phy, false).await?;
        self.reset(op, Reset::Core, false).await?;
        delay(h, self.cfg.timeouts.reset).await;
        self.resetting = false;
        Ok(())
    }
    async fn acquire(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.load_sequencer()?;
        self.hold(op, Resource::Pins, true).await?;
        self.hold(op, Resource::Domain, true).await?;
        // Train at the fastest level and scale down afterwards.
        self.perform(op, Performance::Link(self.cfg.scaled)).await?;
        self.resetting = true;
        self.powered = true;
        self.reset(op, Reset::Endpoint, true).await?;
        delay(h, self.cfg.timeouts.perst).await;
        self.reset_core(h, op).await?;
        enter(h, &mut self.state, State::Training);
        self.connect(h, op).await
    }
    async fn start_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        self.allowed = LinkState::NONE;
        self.blockers = 0;
        let result = self.acquire(h, op).await;
        if let Err(error) = result {
            if error == Error::Gone {
                self.powered = false;
            }
            hw::ignore(h, Wait::Release, self.off(h, op).await);
        }
        self.finish(h, result, State::Running)
    }
    /// Reset the port and train its link. A link the firmware left up is
    /// dropped. After an error the port is off again unless a request
    /// failed too: call [`Self::stop`] before another start.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.start_inner(h, op).await
    }
    async fn turn_off(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.w.elbi.write(e::SYS_CTRL, e::PME_TURN_OFF);
        wait::field(
            h,
            Wait::L2,
            &self.w.parf,
            p::PM_STTS1,
            p::Power::LINK,
            3,
            self.cfg.timeouts.turn_off,
        )
        .await?;
        Ok(())
    }
    async fn off(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.reset(op, Reset::Endpoint, true).await?;
        if self.powered {
            // An earlier attempt may have stopped inside the reset pulse.
            if !self.resetting {
                self.w.phy.write(phy::POWER_DOWN, 0);
                modify(&self.w.parf, p::PHY_CTRL, |x| x.with(p::Phy::POWER_DOWN, 1))?;
                modify(&self.w.parf, p::CONFIG3, |x| x.with(p::Config3::VETO, 1))?;
            }
            self.reset_core(h, op).await?;
            self.powered = false;
        }
        self.release(op).await
    }
    async fn release(&mut self, op: &mut impl AsyncFnMut(Request) -> bool) -> Result<()> {
        self.perform(op, Performance::Off).await?;
        self.hold(op, Resource::Domain, false).await?;
        self.hold(op, Resource::ClkreqWake, false).await?;
        self.hold(op, Resource::Pins, false).await?;
        self.handed = false;
        Ok(())
    }
    /// Stop bus masters and save the endpoint first. Send PME turn-off,
    /// then reset and release everything. An endpoint that does not reach
    /// L2 is reported although power was removed. Retry after a refused
    /// request or a dropped future.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        let live = matches!(self.state, State::Running | State::Handed);
        enter(h, &mut self.state, State::Stopping);
        let result = self.stop_inner(h, op, live).await;
        self.finish(h, result, State::Stopped)
    }
    async fn stop_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        live: bool,
    ) -> Result<()> {
        if self.handed {
            self.regain(op).await?;
        }
        let mut pme = Ok(());
        if live && bus::up(&self.w)? {
            pme = self.turn_off(h).await;
            if pme == Err(Error::Gone) {
                return pme;
            }
        }
        self.off(h, op).await?;
        pme
    }
    /// Release everything without register access, after the caller has
    /// fenced DMA and isolated a port that no longer answers.
    pub async fn release_removed(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.powered = false;
        let result = self.off(h, op).await;
        self.finish(h, result, State::Stopped)
    }
    /// Power cycle a lost link and train again. Fence DMA first. Restore
    /// the endpoint's configuration, then link power, afterwards.
    pub async fn recover(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Running | State::Failed) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        if let Err(error) = self.stop_inner(h, op, false).await {
            return self.finish(h, Err(error), State::Stopped);
        }
        self.start_inner(h, op).await
    }
}
