//! Platform votes and child lifetime.
//! linux: `dwc3-exynos.c` runtime PM and host initialization,
//! `dwc3-exynos-otg.c` role transitions and usb3_phy_control.
use crate::{
    DMA_BITS, Fault, Host, Invalid, Result, Role, Route, Topology, Usb, Version, Wait, Wake, setup,
};
use core::time::Duration;
use hw::{
    Diag, Mmio, Sleep,
    lifecycle::{Votes, enter},
    time::ms,
    wait::delay,
};

hw::flags! {
    /// Integration settings. Keep shared properties consistent with the
    /// generic core configuration.
    pub struct Flags(u16){
        /// Use the accurate SOF path.
        ADJUST_SOF = 0, "adj-sof-accuracy";
        /// Disconnect without a hardware VBUS pad.
        NO_VBUS_PAD = 1, "is_not_vbus_pad";
        /// Control sparse transfers.
        SPARSE = 2, "enable_sprs_transfer";
        /// Elide extra transaction delay.
        NO_EXTRA_DELAY = 3, "no_extra_delay";
        /// Permit Ux exit in Px.
        UX_EXIT_PX = 4, "ux_exit_in_px_quirk";
        /// Select elastic buffering.
        ELASTIC = 5, "elastic_buf_mode_quirk";
        /// Limit 1.80a–1.90a unless Gen2 is explicitly requested.
        FORCE_GEN1 = 6, "force_gen1";
        /// Enter Recovery on a failed U1 or U2 exit.
        EXIT_RECOVERY = 7, "u1u2_exitfail_quirk";
        /// Disable UTMI sleep signalling.
        DISABLE_SLPM = 8, "snps,dis_enblslpm_quirk";
        /// No free-running USB2 clock.
        NO_FREECLK = 9, "snps,dis_u2_freeclk_exists_quirk";
        /// xHCI supports USB3 LPM.
        USB3_LPM = 10, "usb3-lpm-capable";
        /// Disable xHCI USB2 LPM.
        NO_USB2_LPM = 11, "usb2-lpm-disable";
        /// Delay after peripheral disconnect.
        EXTRA_DELAY = 12, "extra_delay";
        /// Allow power gating the companion SuperSpeed port.
        PORT_CONTROL = 13, "port_ctrl_allowed";
    }
}
/// Minimum timing requirements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Optional post-disconnect delay.
    pub disconnect: Duration,
}
impl Timeouts {
    /// linux: dwc3_otg_start_peripheral.
    pub const LINUX: Self = Self {
        disconnect: ms(100),
    };
}
/// Exynos wrapper configuration. Provider handles and actual bus
/// frequencies stay with the platform owner.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Integration quirks.
    pub flags: Flags,
    /// GUCTL.DTOUT in hardware units. Zero preserves the current value.
    pub host_timeout: u16,
    /// GFLADJ.30MHZ for the 19.2 MHz DWC_usb31 integration.
    pub fladj: u8,
    /// Minimum delays.
    pub timeouts: Timeouts,
}
impl Config {
    /// No optional quirks.
    #[must_use]
    pub const fn new(fladj: u8) -> Self {
        Self {
            flags: Flags::NONE,
            host_timeout: 0,
            fladj,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Validate all fields before power-up.
    pub fn validate(self) -> Result<()> {
        if self.host_timeout > 0x7ff || self.fladj > 0x3f {
            return Err(Invalid::Field.into());
        }
        Ok(())
    }
}

/// One externally implemented operation. Disable reverses enable.
/// Unknown optional facilities can acknowledge both directions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Hold power and retention for the shared USB domain.
    Domain,
    /// Block IP idle.
    Active,
    /// Enable the clock list in provider order. Disable in reverse.
    Clocks,
    /// Configure the memory protection and IOMMU paths before DMA.
    Access,
    /// Start eUSB with the orientation, deferring PIPE.
    Phy,
    /// Enable the shared combo PHY and apply calibration.
    Pipe,
    /// Reserve or return the lane assignment. Program or release the
    /// Type-C mux here, before USB starts on a changed allocation.
    Display,
    /// System wake lock for an active data role.
    Awake,
    /// Latency and performance votes for the effective speed.
    Performance,
    /// Initialize the generic DWC3 core with a mapped event buffer.
    /// Release it only after stopping all child DMA.
    Core,
    /// Set data role and obtain the corresponding handoff. On release
    /// stop any residual role activity.
    Port,
    /// Start xHCI or connect the gadget. On release drain interrupts,
    /// reclaim all borrowed rings and halt or disconnect.
    Transport,
    /// Reduce the active bus clock for USB2-only traffic.
    Reduced,
    /// Power down the xHCI SuperSpeed root port and disable RX detect
    /// where the PHY supports manual control.
    PortOff,
    /// Enter USB bus suspend, quiesce events and save transport state.
    TransportSleep,
    /// Suspend the core after the child.
    CoreSleep,
    /// Arm or disarm the PHY wake detectors.
    Assist,
    /// Enable wake routing, or mask and synchronize pending IRQs.
    WakeIrq,
    /// Vote for the lowest bus clock in retention.
    IdleBus,
}

/// Arguments to one bounded operation. Resolve interrupted requests
/// on the next call, in whichever direction it specifies. Providers
/// should test their own claim before taking or releasing a shared
/// reference and finish any pending hardware handoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// Provider or consumer.
    pub resource: Resource,
    /// Acquire, enable or enter. False for release.
    pub enable: bool,
    /// Current allocation. Use [`Route::effective`] for USB settings.
    pub route: Route,
    /// xHCI options after core identification in host mode.
    pub host: Option<Host>,
    /// Wake detectors during retained suspend and resume.
    pub wake: Option<Wake>,
    /// The attempted suspend was aborted. Cancel the PHY assistance
    /// instead of waiting for a wake event.
    pub abort: bool,
}

/// Controller lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No I/O.
    Attached,
    /// Powering up.
    Reset,
    /// Changing allocation or configuring a child.
    Configuring,
    /// USB, DP or both in use.
    Running,
    /// Processor sleeping while a remote producer drives xHCI.
    Parked,
    /// Entering retention.
    Suspending,
    /// Retaining core state.
    Suspended,
    /// Restoring child activity.
    Resuming,
    /// Releasing votes.
    Stopping,
    /// No active votes.
    Stopped,
    /// Recover through stop.
    Failed,
}
hw::staged! {State{
    Attached=>Attached,Reset=>Reset,Configuring=>Configured,Running=>Running,
    Parked=>Running,Suspending=>Running,Suspended=>Stopped,Resuming=>Configured,Stopping=>Stopped,
    Stopped=>Stopped,Failed=>Failed,
}}

/// Exclusive owner of the wrapper and its outstanding provider votes.
pub struct Controller<M> {
    mmio: M,
    cfg: Config,
    state: State,
    route: Option<Route>,
    version: Option<Version>,
    votes: Votes,
    topology: Topology,
    wake: Option<Wake>,
    abort: bool,
    restore_awake: bool,
    disconnect_pending: bool,
}
impl<M: Mmio> Controller<M> {
    /// Validate without accessing the mapping. Offset zero is xHCI.
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            route: None,
            version: None,
            votes: Votes::new(),
            topology: Topology::EMPTY,
            wake: None,
            abort: false,
            restore_awake: false,
            disconnect_pending: false,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current or transitioning allocation.
    #[must_use]
    pub const fn route(&self) -> Option<Route> {
        self.route
    }
    /// Revision of the active USB core.
    #[must_use]
    pub const fn version(&self) -> Option<Version> {
        self.version
    }
    /// Last supplied host snapshot.
    #[must_use]
    pub const fn topology(&self) -> Topology {
        self.topology
    }
    /// Active combo PHY vote.
    #[must_use]
    pub const fn pipe_enabled(&self) -> bool {
        self.has(Resource::Pipe)
    }
    /// Reclaim the mapping after shutdown.
    pub fn into_inner(self) -> M {
        self.mmio
    }
    const fn has(&self, r: Resource) -> bool {
        matches!(self.votes.status(r as u8), Some(true))
    }
    fn host(&self) -> Option<Host> {
        if self.route?.usb?.role != Role::Host {
            return None;
        }
        Some(Host {
            dma_bits: DMA_BITS,
            broken_port_ped: self.version?.broken_ped(),
            usb3_lpm: self.cfg.flags.contains(Flags::USB3_LPM),
            disable_usb2_lpm: self.cfg.flags.contains(Flags::NO_USB2_LPM),
        })
    }
    async fn vote(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        if self.votes.status(resource as u8) == Some(enable) {
            return Ok(());
        }
        let req = Request {
            resource,
            enable,
            route: self.route.ok_or(Invalid::State)?,
            host: self.host(),
            wake: self.wake,
            abort: self.abort,
        };
        if !self
            .votes
            .set(resource as u8, enable, async || op(req).await)
            .await
        {
            return Err(Fault::Resource { resource, enable }.into());
        }
        Ok(())
    }
    async fn group(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        resources: &[Resource],
        enable: bool,
    ) -> Result<()> {
        for &r in resources {
            self.vote(op, r, enable).await?;
        }
        Ok(())
    }
    fn finish(
        &mut self,
        h: &(impl Diag + ?Sized),
        outcome: Result<()>,
        success: State,
    ) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if outcome.is_ok() {
                success
            } else {
                State::Failed
            },
        );
        outcome
    }
    fn active(&self) -> Result<Route> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.route.ok_or_else(|| Invalid::State.into())
    }
    // linux: dwc3_otg_start_host, dwc3_otg_start_peripheral.
    async fn acquire_role(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        usb: Usb,
    ) -> Result<()> {
        use Resource as R;
        self.group(op, &[R::Awake, R::Performance, R::Core], true)
            .await?;
        let ver = setup::identify(&self.mmio, usb.role)?;
        self.version = Some(ver);
        self.vote(op, R::Port, true).await?;
        setup::configure(&self.mmio, self.cfg, ver, usb)?;
        self.disconnect_pending = usb.role == Role::Device;
        if let Err(e) = self.vote(op, R::Transport, true).await {
            self.disconnect_pending = false;
            return Err(e);
        }
        self.vote(op, R::Reduced, !usb.maximum.is_superspeed())
            .await
    }
    async fn release_role(
        &mut self,
        h: &(impl Sleep + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        use Resource as R;
        self.group(op, &[R::Reduced, R::PortOff], false).await?;
        if self.votes.status(R::Port as u8) != Some(false) && self.host().is_some() {
            setup::suspend_phy(&self.mmio, false)?;
        }
        self.vote(op, R::Transport, false).await?;
        if self.disconnect_pending {
            if self.cfg.flags.contains(Flags::NO_VBUS_PAD) {
                setup::disconnect(&self.mmio)?;
            }
            if self.cfg.flags.contains(Flags::EXTRA_DELAY) {
                delay(h, self.cfg.timeouts.disconnect).await;
            }
            self.disconnect_pending = false;
        }
        self.group(op, &[R::Port, R::Core, R::Performance, R::Awake], false)
            .await?;
        self.topology = Topology::EMPTY;
        self.version = None;
        Ok(())
    }
    // linux: usb3_phy_control.
    async fn pipe(&mut self, op: &mut impl AsyncFnMut(Request) -> bool, on: bool) -> Result<()> {
        if self.votes.status(Resource::Pipe as u8) == Some(on) {
            return Ok(());
        }
        if self.has(Resource::Core) {
            setup::suspend_phy(&self.mmio, false)?;
        }
        self.vote(op, Resource::Pipe, on).await?;
        if self.has(Resource::Core) {
            setup::suspend_phy(&self.mmio, true)?;
        }
        Ok(())
    }
    async fn cold(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        route: Route,
    ) -> Result<()> {
        use Resource as R;
        self.group(
            op,
            &[R::Domain, R::Active, R::Clocks, R::Access, R::Phy],
            true,
        )
        .await?;
        self.pipe(op, route.pipe()).await?;
        self.vote(op, R::Display, route.display.is_some()).await?;
        enter(h, &mut self.state, State::Configuring);
        if let Some(usb) = route.effective() {
            self.acquire_role(op, usb).await?;
        }
        Ok(())
    }

    /// Power up and serve the first consumer or pair of consumers.
    /// A failed start unwinds in reverse dependency order.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        route: Route,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        route.validate()?;
        self.route = Some(route);
        enter(h, &mut self.state, State::Reset);
        let r = self.cold(h, op, route).await;
        if r.is_err() {
            // linux: dwc3_otg_start_host. Preserve the original failure.
            hw::ignore(h, Wait::Release, self.release(h, op).await);
        }
        self.finish(h, r, State::Running)
    }
    async fn reassign(
        &mut self,
        h: &(impl Sleep + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        old: Route,
        next: Route,
    ) -> Result<()> {
        let keep = old.same_transport(next);
        if !keep {
            self.release_role(h, op).await?;
        }
        if old.display != next.display {
            self.vote(op, Resource::Display, false).await?;
        }
        self.route = Some(next);
        let shared = next.display.is_some();
        self.pipe(op, next.pipe() && (shared || !self.topology.drop_pipe()))
            .await?;
        self.vote(op, Resource::Display, shared).await?;
        if !keep && let Some(usb) = next.effective() {
            self.acquire_role(op, usb).await?;
        }
        Ok(())
    }
    /// Apply a debounced role, speed or alternate-mode change. Detach on
    /// `None`. Keep the PHY up for unchanged orientation and retain the
    /// child when its effective USB settings are unchanged. The display
    /// owner must quiesce an old assignment before replacing it. If an
    /// in-place change fails, end any retained DP link and call stop.
    pub async fn switch(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        next: Option<Route>,
    ) -> Result<()> {
        let Some(next) = next else {
            return self.stop(h, op).await;
        };
        next.validate()?;
        if matches!(self.state, State::Attached | State::Stopped) {
            return self.start(h, op, next).await;
        }
        let old = self.active()?;
        if next == old {
            return Ok(());
        }
        if next.orientation != old.orientation {
            self.stop(h, op).await?;
            return self.start(h, op, next).await;
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.reassign(h, op, old, next).await;
        self.finish(h, r, State::Running)
    }

    /// Restart a quiescent host PIPE after a link fault. A DP consumer
    /// or an inactive SuperSpeed path precludes this operation.
    pub async fn restart_pipe(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        let route = self.active()?;
        if self.host().is_none() || route.display.is_some() || !self.pipe_enabled() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.pipe(op, false).await?;
            self.pipe(op, true).await
        }
        .await;
        self.finish(h, r, State::Running)
    }

    /// Select the bus clock for a peripheral connection. Pass `None`
    /// before accepting a new connection at the configured maximum.
    pub async fn connected(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        speed: Option<usb::wire::ch9::Speed>,
    ) -> Result<()> {
        let Some(Usb {
            role: Role::Device,
            maximum,
        }) = self.active()?.effective()
        else {
            return Err(Invalid::State.into());
        };
        let speed = speed.unwrap_or(maximum);
        if speed > maximum || speed == usb::wire::ch9::Speed::Low {
            return Err(Invalid::Speed.into());
        }
        self.vote(op, Resource::Reduced, !speed.is_superspeed())
            .await
    }
    /// Recompute root port power and the shared wake lock after host
    /// topology changes. Never cycle a combo PHY leased to DP.
    pub async fn ports(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        topology: Topology,
    ) -> Result<()> {
        use Resource as R;
        let route = self.active()?;
        let Some(Usb {
            role: Role::Host,
            maximum,
        }) = route.effective()
        else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            let off = self.cfg.flags.contains(Flags::PORT_CONTROL)
                && topology.usb2_only()
                && maximum.is_superspeed();
            if !topology.autosuspend() {
                self.vote(op, R::Awake, true).await?;
            }
            let reduced = !maximum.is_superspeed() || topology.usb2_only();
            if !reduced {
                self.vote(op, R::Reduced, false).await?;
            }
            if off {
                self.vote(op, R::PortOff, true).await?;
            }
            self.pipe(
                op,
                route.display.is_some() || (route.pipe() && !topology.drop_pipe()),
            )
            .await?;
            self.vote(op, R::PortOff, off).await?;
            self.vote(op, R::Reduced, reduced).await?;
            self.vote(op, R::Awake, !topology.autosuspend()).await?;
            self.topology = topology;
            Ok(())
        }
        .await;
        self.finish(h, r, State::Running)
    }

    async fn sleep(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        route: Route,
        wake: Wake,
    ) -> Result<()> {
        use Resource as R;
        self.group(op, &[R::TransportSleep, R::CoreSleep], true)
            .await?;
        if wake != Wake::NONE {
            self.group(op, &[R::Assist, R::WakeIrq], true).await?;
        }
        self.vote(op, R::Awake, false).await?;
        if route.display.is_none() {
            self.vote(op, R::IdleBus, true).await?;
            self.group(op, &[R::Clocks, R::Active], false).await?;
        }
        Ok(())
    }
    async fn restore(&mut self, op: &mut impl AsyncFnMut(Request) -> bool) -> Result<()> {
        use Resource as R;
        if self.wake.is_none() {
            return Ok(());
        }
        self.group(op, &[R::Active, R::Clocks], true).await?;
        self.vote(op, R::IdleBus, false).await?;
        self.vote(op, R::Awake, self.restore_awake).await?;
        self.group(
            op,
            &[R::WakeIrq, R::Assist, R::CoreSleep, R::TransportSleep],
            false,
        )
        .await?;
        self.wake = None;
        self.abort = false;
        Ok(())
    }
    /// Keep xHCI running across processor sleep for active audio DMA.
    /// The caller confirms an offloaded stream, retains all mappings
    /// and arranges wake-capable interrupt delivery. Synchronize local
    /// host work before this call. No transport, clock, PHY or wake
    /// callback is issued. Resume before any role change or shutdown.
    /// linux: `aoc/usb/usb_hooks_impl_whi.c` usb_vendor_dev_suspend
    /// and `xhci-exynos.c` xhci_exynos_suspend.
    pub fn park_host(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let route = self.active()?;
        if route.effective().is_none_or(|u| u.role != Role::Host) {
            return Err(Invalid::State.into());
        }
        if !self.topology.allows_offload() || self.has(Resource::Awake) {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Parked);
        Ok(())
    }
    /// Enter retained USB suspend. Release clock and active votes only
    /// when there is no simultaneous display user. On rejection restore
    /// all completed steps before returning.
    pub async fn suspend(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        wake: Wake,
    ) -> Result<()> {
        let route = self.active()?;
        let usb = route.effective().ok_or(Invalid::State)?;
        if !self.topology.autosuspend() {
            return Err(Invalid::Busy.into());
        }
        if wake.u3.is_some()
            && (!self.pipe_enabled() || !usb.maximum.is_superspeed() || self.has(Resource::PortOff))
        {
            return Err(Invalid::Wake.into());
        }
        self.restore_awake = self.has(Resource::Awake);
        self.wake = Some(wake);
        self.abort = true;
        enter(h, &mut self.state, State::Suspending);
        if let Err(e) = self.sleep(op, route, wake).await {
            let restore = self.restore(op).await;
            let state = if restore.is_ok() {
                State::Running
            } else {
                State::Failed
            };
            // linux: xhci_exynos_suspend. Keep the first provider error.
            hw::ignore(h, Wait::Release, restore);
            enter(h, &mut self.state, state);
            return Err(e);
        }
        self.abort = false;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Restore clocks and the retained children. Pass `abort` if system
    /// suspend was cancelled and no wake handshake is expected.
    /// After [`Self::park_host`] this only restores local ownership.
    /// Verify the remote firmware generation and process pending host
    /// interrupts before accepting new traffic.
    pub async fn resume(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        abort: bool,
    ) -> Result<()> {
        if self.state == State::Parked {
            enter(h, &mut self.state, State::Running);
            return Ok(());
        }
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.abort = abort;
        enter(h, &mut self.state, State::Resuming);
        let r = self.restore(op).await;
        self.finish(h, r, State::Running)
    }
    async fn release(
        &mut self,
        h: &(impl Sleep + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        use Resource as R;
        self.restore(op).await?;
        self.release_role(h, op).await?;
        self.group(
            op,
            &[
                R::Display,
                R::Pipe,
                R::Phy,
                R::Access,
                R::Clocks,
                R::Active,
                R::Domain,
            ],
            false,
        )
        .await?;
        self.route = None;
        Ok(())
    }
    /// Complete or retry shutdown. End DP activity first. Retained
    /// children are resumed before teardown.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if self.state == State::Parked {
            return Err(Invalid::Busy.into());
        }
        if self.state == State::Suspended {
            self.abort = true;
        }
        enter(h, &mut self.state, State::Stopping);
        let r = self.release(h, op).await;
        self.finish(h, r, State::Stopped)
    }

    /// Release outstanding software votes after permanent removal.
    /// The owner guarantees DMA isolation and interrupt synchronization
    /// and must use removal-safe callbacks with no hardware access.
    pub async fn release_removed(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        use Resource as R;
        enter(h, &mut self.state, State::Failed);
        self.abort = true;
        self.group(
            op,
            &[
                R::WakeIrq,
                R::Assist,
                R::CoreSleep,
                R::TransportSleep,
                R::IdleBus,
                R::PortOff,
                R::Reduced,
                R::Transport,
                R::Port,
                R::Core,
                R::Performance,
                R::Awake,
                R::Display,
                R::Pipe,
                R::Phy,
                R::Access,
                R::Clocks,
                R::Active,
                R::Domain,
            ],
            false,
        )
        .await?;
        self.abort = false;
        self.disconnect_pending = false;
        self.wake = None;
        self.route = None;
        self.version = None;
        self.topology = Topology::EMPTY;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
