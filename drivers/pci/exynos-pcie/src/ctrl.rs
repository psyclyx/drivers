//! Root-port lifetime, power votes and bounded reset sequencing.
//! linux: `pcie-exynos-rc.c` exynos_pcie_rc_poweron,
//! exynos_pcie_rc_poweroff and exynos_pcie_rc_resumed_phydown.
mod reset;
use crate::{
    Aperture, Error, Fault, Invalid, LinkPower, LinkSpeed, Msi, Port, Profile, Region, Result,
    Suspend, Wait,
    atu::{self, Regions},
    irq::Allocator,
    regs::{elbi as e, soc},
    setup::{modify, read},
};
use core::time::Duration;
use hw::{
    Diag, Mmio, Sleep,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait::Bound,
};
use reset::Reset;

/// Optional link training retries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Training attempts, including the first one.
    pub attempts: u8,
}
impl Retries {
    /// Linux exynos_pcie_rc_establish_link retry budget.
    pub const LINUX: Self = Self { attempts: 10 };
}

/// Hardware timing. Configure the PERST# release delay
/// separately in [`Config::perst`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// External PLL ungating delay.
    pub reference: Duration,
    /// PHY reset pulse and PLL polling guard.
    pub reset: Duration,
    /// PMA per-lane shutdown step.
    pub lane: Duration,
    /// PCS power override dwell.
    pub pcs: Duration,
    /// Common bias power-down dwell.
    pub bias: Duration,
    /// Root power reset pulse.
    pub power_reset: Duration,
    /// Each PHY lock and offset calibration.
    pub lock: Bound,
    /// PMA PLL shutdown.
    pub power_down: Bound,
    /// Each receiver sample.
    pub eye: Bound,
    /// Training and final link stabilization.
    pub link: Bound,
    /// Minimum settling time for links above Gen1.
    pub settle: Duration,
    /// iATU enable readback.
    pub atu: Bound,
    /// Directed link speed or width change.
    pub change: Bound,
    /// Software L1 exit.
    pub exit: Bound,
    /// PME acknowledgement and L2 idle.
    pub turn_off: Bound,
}
impl Timeouts {
    /// Linux defaults for the Exynos Gen3 port and DesignWare iATU.
    pub const LINUX: Self = Self {
        reference: us(100),
        reset: us(10),
        lane: us(1),
        pcs: us(5),
        bias: us(50),
        power_reset: us(20),
        lock: Bound::new(ms(100), us(10)),
        power_down: Bound::new(us(100), us(1)),
        eye: Bound::new(us(100), us(1)),
        link: Bound::new(ms(48), us(10)),
        settle: us(2800),
        atu: Bound::new(ms(45), ms(9)),
        change: Bound::new(ms(100), us(10)),
        exit: Bound::new(ms(3), us(10)),
        turn_off: Bound::new(ms(20), us(10)),
    };
    fn valid(&self) -> bool {
        [
            self.lock,
            self.power_down,
            self.eye,
            self.link,
            self.atu,
            self.change,
            self.exit,
            self.turn_off,
        ]
        .into_iter()
        .all(Bound::is_paced)
    }
}
/// Optional instruction-assist image. Use only trusted programs
/// appropriate to this IP revision. The caller owns all three addresses.
#[derive(Debug, Clone, Copy)]
pub struct Program<'a> {
    /// ELBI base on the peripheral bus.
    pub elbi: u32,
    /// PMA base.
    pub pma: u32,
    /// Assist engine base.
    pub local: u32,
    /// Loop timing in hardware units.
    pub timer: u32,
    /// Pairs of little-endian instruction and argument dwords in host order.
    pub words: &'a [u32],
}
hw::flags! {
    /// Port configuration.
    pub struct Flags(u8){
        /// Enable IO cache coherence in DBI and SYSREG.
        COHERENT=0,"use-cache-coherency";
        /// Fail after the final training attempt if speed or width is below target.
        REQUIRE_TARGET=1,"require-target";
    }
}
/// Settings for one Gen3 root port. Supply only windows implemented
/// and assigned to this controller.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// PHY and clock variant.
    pub port: Port,
    /// Interoperability settings.
    pub profile: Profile,
    /// Maximum negotiated speed.
    pub speed: LinkSpeed,
    /// Initial target width.
    pub width: u8,
    /// Primary bus number.
    pub primary: u8,
    /// Highest routed bus number.
    pub last: u8,
    /// CPU physical configuration viewport.
    pub config: Aperture,
    /// Initial outbound memory regions, starting at index 1.
    pub outbound: &'a [Region],
    /// Initial inbound address regions, starting at index 0.
    pub inbound: &'a [Region],
    /// Outbound capacity including the reserved configuration region.
    pub outbound_count: u8,
    /// Inbound capacity.
    pub inbound_count: u8,
    /// iATU range alignment in bytes.
    pub granularity: u32,
    /// Integrated MSI settings. Use [`None`] for INTx only.
    pub msi: Option<Msi>,
    /// Auxiliary clock frequency in MHz.
    pub aux_mhz: u8,
    /// Optional TX deemphasis code for the single-lane PHY.
    pub de_emphasis: Option<u8>,
    /// Optional instruction-assist program.
    pub program: Option<Program<'a>>,
    /// Minimum delay after deasserting the endpoint's reset.
    pub perst: Duration,
    /// Platform options.
    pub flags: Flags,
    /// Retry budget.
    pub retries: Retries,
    /// Hardware wait policy.
    pub timeouts: Timeouts,
}
impl<'a> Config<'a> {
    /// Full width at Gen3, direct endpoint, 26 MHz AUX and INTx.
    /// Adjust the viewport counts before adding more regions.
    #[must_use]
    pub const fn new(
        port: Port,
        config: Aperture,
        outbound: &'a [Region],
        perst: Duration,
    ) -> Self {
        Self {
            port,
            profile: Profile::Generic,
            speed: LinkSpeed::Gt8,
            width: port.lanes(),
            primary: 0,
            last: 1,
            config,
            outbound,
            inbound: &[],
            outbound_count: (outbound.len() as u8).saturating_add(1),
            inbound_count: 0,
            granularity: 4096,
            msi: None,
            aux_mhz: 26,
            de_emphasis: None,
            program: None,
            perst,
            flags: Flags::NONE,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }
    fn settings(&self) -> Result<()> {
        if self.speed > LinkSpeed::Gt8
            || self.width == 0
            || self.width > self.port.lanes()
            || self.retries.attempts == 0
            || !self.timeouts.valid()
        {
            return Err(Invalid::Link.into());
        }
        if self.primary >= self.last {
            return Err(Invalid::Bus.into());
        }
        if self.aux_mhz == 0
            || self
                .de_emphasis
                .is_some_and(|v| v > 31 || self.port != Port::Single)
        {
            return Err(Invalid::Tuning.into());
        }
        if self.program.is_some_and(|p| {
            p.words.is_empty()
                || p.words.len() > 960
                || !p.words.len().is_multiple_of(2)
                || (p.elbi | p.pma | p.local) & 3 != 0
        }) {
            return Err(Invalid::Program.into());
        }
        if let Some(msi) = self.msi {
            msi.validate()?;
        }
        Ok(())
    }
    /// Check link policy, alignment, both ends of each range, window
    /// collisions, image format and MSI settings.
    pub fn validate(&self) -> Result<()> {
        self.settings()?;
        Regions::new(self)?;
        Ok(())
    }
}
/// Independent register mappings, each starting at its block base.
#[derive(Debug, Clone)]
pub struct Windows<M> {
    /// Subsystem ELBI, including PHY reset controls.
    pub elbi: M,
    /// Local clock mux.
    pub soc: M,
    /// PLL debug and overrides.
    pub udbg: M,
    /// PMA including all lanes.
    pub pma: M,
    /// AXI shareability controls.
    pub sysreg: M,
    /// Root DBI including DBI2 and unrolled iATU.
    pub dbi: M,
    /// PHY control and status.
    pub pcs: M,
    /// First 4 KiB of the mapped configuration aperture.
    pub config: M,
    /// Optional instruction assist.
    pub ia: Option<M>,
}
/// Provider calls. The second argument enables the resource on true and
/// reverses it on false. Make each request idempotent across cancellation.
/// Unused optional resources can acknowledge both.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Runtime power for the port.
    Domain,
    /// Bypass PHY isolation.
    Bypass,
    /// Controller clocks.
    Clocks,
    /// Prevent IP idle.
    Active,
    /// Minimum bus performance.
    Performance,
    /// Install the IOMMU, DMA and protection configuration.
    Access,
    /// Active pins with PERST# initially asserted.
    Pins,
    /// Endpoint power and reference clock. Meet all pre-reset delays.
    Endpoint,
    /// PHY clocks.
    PhyClocks,
    /// Apply the port's PMU override bit 10 after PHY calibration.
    Override,
    /// Deassert PERST# on true, assert it on false. Meet the minimum
    /// assertion duration on every reattempt.
    PerstReleased,
    /// Enable physical interrupt lines. Mask and synchronize on false.
    Irq,
    /// Route a retained port's wake interrupt and arm system wake.
    Wake,
}
/// Controller lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No register access yet.
    Attached,
    /// Acquiring votes or resetting.
    Reset,
    /// Waiting for the link.
    Training,
    /// A mapping or negotiated parameter is changing.
    Configuring,
    /// Ready for enumeration and traffic.
    Running,
    /// Sampling the receiver.
    Measuring,
    /// Preparing for sleep.
    Suspending,
    /// Sleeping with or without retained context.
    Suspended,
    /// Resuming a retained link.
    Resuming,
    /// Powering down.
    Stopping,
    /// All votes released.
    Stopped,
    /// Stop or recover before reusing.
    Failed,
}
hw::staged! {State{Attached=>Attached,Reset=>Reset,Training=>Configured,Configuring=>Configured,
Running=>Running,Measuring=>Running,Suspending=>Running,Suspended=>Stopped,
Resuming=>Configured,Stopping=>Stopped,Stopped=>Stopped,Failed=>Failed,}}

/// One exclusive controller owner. No allocator or global port table.
pub struct Controller<'a, M> {
    pub(crate) w: Windows<M>,
    pub(crate) cfg: Config<'a>,
    pub(crate) state: State,
    pub(crate) regions: Regions,
    pub(crate) msi: Allocator,
    pub(crate) speed: LinkSpeed,
    pub(crate) width: u8,
    pub(crate) powered: bool,
    pub(crate) sleep: Option<Suspend>,
    pub(crate) power: LinkPower,
    pub(crate) blockers: u32,
    votes: Votes,
    reset: Reset,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Validate settings and store caller mappings. No hardware access.
    pub fn new(w: Windows<M>, cfg: Config<'a>) -> Result<Self> {
        cfg.settings()?;
        let regions = Regions::new(&cfg)?;
        if cfg.program.is_some() && w.ia.is_none() {
            return Err(Invalid::Program.into());
        }
        Ok(Self {
            w,
            cfg,
            regions,
            state: State::Attached,
            msi: Allocator::EMPTY,
            speed: cfg.speed,
            width: cfg.width,
            powered: false,
            sleep: None,
            power: LinkPower::Off,
            blockers: 0,
            votes: Votes::new(),
            reset: Reset::Idle,
        })
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Reclaim mappings after shutdown.
    pub fn into_inner(self) -> Windows<M> {
        self.w
    }
    /// Whether a resource is held or an interrupted operation may
    /// have left it enabled. Use [`Self::vote_status`] for certainty.
    #[must_use]
    pub const fn has(&self, resource: Resource) -> bool {
        !matches!(self.vote_status(resource), Some(false))
    }
    /// Last confirmed request. None after dropping a provider future.
    #[must_use]
    pub const fn vote_status(&self, resource: Resource) -> Option<bool> {
        self.votes.status(resource as u8)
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
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                success
            } else {
                State::Failed
            },
        );
        result
    }
    pub(crate) async fn vote(
        &mut self,
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        if !self
            .votes
            .set(resource as u8, enable, async || op(resource, enable).await)
            .await
        {
            return Err(Fault::Resource { resource, enable }.into());
        }
        Ok(())
    }
    async fn group(
        &mut self,
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
        order: &[Resource],
        enable: bool,
    ) -> Result<()> {
        for &r in order {
            self.vote(op, r, enable).await?;
        }
        Ok(())
    }
    async fn acquire(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        use Resource as R;
        self.group(
            op,
            &[
                R::Domain,
                R::Bypass,
                R::Clocks,
                R::Active,
                R::Performance,
                R::Access,
                R::Pins,
                R::Endpoint,
            ],
            true,
        )
        .await?;
        self.powered = true;
        read(&self.w.elbi, e::STATE)?;
        self.disable_interrupts(false)?;
        self.w.soc.write(soc::MODE, 0x15);
        self.clear_power_down(h).await?;
        enter(h, &mut self.state, State::Training);
        self.train(h, op).await
    }
    async fn release(&mut self, op: &mut impl AsyncFnMut(Resource, bool) -> bool) -> Result<()> {
        use Resource as R;
        self.group(
            op,
            &[
                R::Wake,
                R::Irq,
                R::PerstReleased,
                R::Override,
                R::PhyClocks,
                R::Endpoint,
                R::Pins,
                R::Access,
                R::Performance,
                R::Active,
                R::Clocks,
                R::Bypass,
                R::Domain,
            ],
            false,
        )
        .await
    }
    pub(crate) async fn start_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.msi.restart();
        enter(h, &mut self.state, State::Reset);
        self.sleep = None;
        self.power = LinkPower::Off;
        let result = self.acquire(h, op).await;
        if let Err(error) = result {
            // linux: exynos_pcie_rc_poweron -> poweron_fail. Preserve the
            // primary failure and keep outstanding votes available for retry.
            if error == Error::Gone {
                self.powered = false;
                self.reset = Reset::Idle;
                hw::ignore(h, Wait::Release, self.release(op).await);
            } else {
                hw::ignore(h, Wait::Release, self.off(h, op, false).await);
            }
        }
        self.finish(h, result, State::Running)
    }
    /// Establish the root port. On failure, inspect the primary error and
    /// finish shutdown with [`Self::stop`] before another start.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.start_inner(h, op).await
    }
    pub(crate) async fn off(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
        orderly: bool,
    ) -> Result<()> {
        self.vote(op, Resource::Wake, false).await?;
        self.vote(op, Resource::Irq, false).await?;
        let mut pme = Ok(());
        if self.powered {
            self.finish_reset(h).await?;
            if self.reset == Reset::Idle {
                let up = atu::link(&self.w.elbi)?.up();
                self.disable_interrupts(up)?;
                if orderly && up && self.has(Resource::PerstReleased) {
                    pme = self.turn_off(h).await;
                    if pme == Err(Error::Gone) {
                        return pme;
                    }
                }
                self.disable_assist();
                if self.has(Resource::Override) {
                    self.disable_atu();
                    self.coherency(false)?;
                }
                modify(&self.w.elbi, e::HISTORY, |x| {
                    x.without(e::Control::ENABLE).without(e::Control::CLEAR)
                })?;
                self.vote(op, Resource::PerstReleased, false).await?;
                modify(&self.w.soc, soc::MODE, |x| x & !3)?;
                self.w.elbi.write(e::LTSSM, e::Training(0));
                self.shutdown_reset(h)?;
                self.finish_reset(h).await?;
            }
            self.finish_shutdown(h).await?;
        }
        self.release(op).await?;
        pme
    }
    fn reset_software(&mut self) -> Result<()> {
        self.msi.clear();
        self.regions = Regions::new(&self.cfg)?;
        self.sleep = None;
        self.blockers = 0;
        self.power = LinkPower::Off;
        self.speed = self.cfg.speed;
        self.width = self.cfg.width;
        Ok(())
    }
    /// Stop bus masters first. Attempt orderly PME shutdown on a live
    /// link, then reset, power down and release all votes. A PME timeout
    /// is reported even if power was removed. Retry after provider errors.
    /// On cancellation retry with the same clock. An interrupted reset
    /// pulse or PLL gating interval finishes before releasing the votes.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let orderly = matches!(self.state, State::Running | State::Suspended);
        enter(h, &mut self.state, State::Stopping);
        let result = self.off(h, op, orderly).await;
        if result.is_ok() {
            self.reset_software()?;
        }
        self.finish(h, result, State::Stopped)
    }
    /// Release votes without register access after the caller has fenced
    /// all DMA and isolated a removed controller.
    pub async fn release_removed(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.powered = false;
        self.reset = Reset::Idle;
        let result = self.release(op).await;
        if result.is_ok() {
            self.reset_software()?;
        }
        self.finish(h, result, State::Stopped)
    }
    /// Reset a faulted link and train again, retaining MSI allocations
    /// and address windows. Fence DMA before entering and replay endpoint
    /// configuration afterwards.
    pub async fn recover(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Running | State::Failed) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        if let Err(error) = self.off(h, op, false).await {
            return self.finish(h, Err(error), State::Stopped);
        }
        self.start_inner(h, op).await
    }
    /// Put an unused port into PHY power down at handoff. Requires the
    /// firmware link to be idle with endpoint reset already asserted.
    pub async fn park(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        use Resource as R;
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        let acquire = self
            .group(op, &[R::Domain, R::Bypass, R::Clocks, R::PhyClocks], true)
            .await;
        self.powered = acquire.is_ok();
        let result = self.off(h, op, false).await;
        self.finish(h, acquire.and(result), State::Stopped)
    }
}
