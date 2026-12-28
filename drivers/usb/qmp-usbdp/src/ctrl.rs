//! Common power and reset domain, USB PCS and LFPS/receiver wake.
use crate::{
    Clocks, Error, Fault, Invalid, Layout, Link, Mode, Result, Route, Unsupported, Wait, Wake,
    Write, regs as r, tuning,
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Diag, Fence, Hal, Mmio, Reg,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait,
};

/// External hardware controlled by the caller. Apply a bounded change in
/// the callback. Return true for success, false for unchanged on failure.
/// Boolean true means enable or assert. Absent optional clocks succeed
/// without effect. Preserve other users' votes on shared providers.
/// Reconcile interrupted requests idempotently in the requested direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Digital supply with platform voltage and load votes.
    Vdd,
    /// Analogue regulator. Linux's default is 1.2 V and 30 mA.
    Core,
    /// Reference source.
    RefClkSrc,
    /// Optional gated reference.
    RefClk,
    /// Common auxiliary clock.
    ComAux,
    /// USB auxiliary clock, maximum supported rate.
    Aux,
    /// Optional AHB clock.
    CfgAhb,
    /// Select the external PHY PIPE parent for true, XO for false.
    PipeMux,
    /// PIPE gate.
    Pipe,
    /// Shared active-high reset.
    GlobalReset,
    /// USB CSR active-high reset.
    UsbReset,
    /// Set and enable or release both DP output clocks.
    DpClocks(Clocks),
    /// The PHY's own power domain, for layouts that have one. First on,
    /// last off, and released during suspend. Count this vote together
    /// with a display driver's. With a cable in host mode keep the domain
    /// on during suspend, or the PHY forgets its setup.
    /// linux: `msm_ssphy_qmp_notify_connect`, `GENPD_FLAG_ALWAYS_ON`.
    Domain,
}

impl Resource {
    const fn id(self) -> u8 {
        match self {
            Self::Vdd => 0,
            Self::Core => 1,
            Self::RefClkSrc => 2,
            Self::RefClk => 3,
            Self::ComAux => 4,
            Self::Aux => 5,
            Self::CfgAhb => 6,
            Self::PipeMux => 7,
            Self::Pipe => 8,
            Self::GlobalReset => 9,
            Self::UsbReset => 10,
            Self::DpClocks(_) => 11,
            Self::Domain => 12,
        }
    }
}

// linux: msm_ssusb_qmp_ldo_enable and msm_ssphy_qmp_enable_clks.
const RESOURCES: [Resource; 9] = [
    Resource::Vdd,
    Resource::Core,
    Resource::RefClkSrc,
    Resource::RefClk,
    Resource::ComAux,
    Resource::Aux,
    Resource::CfgAhb,
    Resource::PipeMux,
    Resource::Pipe,
];
const RAILS: usize = 2;
const ON: usize = RESOURCES.len();

/// USB initialization data.
#[derive(Debug, Clone, Copy)]
pub enum UsbProgram<'a> {
    /// Generic v3 SerDes, TX, RX and PCS programs followed by the supplied
    /// overrides, if any. linux: `qmp_combo_usb_power_on`.
    V3(&'a [Write]),
    /// A complete, ordered replacement. linux: `configure_phy_regs`.
    Custom(&'a [Write]),
}

/// Hardware bounds.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// PCS readiness.
    pub usb: Bound,
    /// Optional minimum delay after the USB program.
    pub power_up: Duration,
    /// DP PLL acquisition.
    pub dp_pll: Bound,
    /// DP port readiness.
    pub dp_ready: Bound,
    /// DP PHY retrigger delay.
    pub dp_retrigger: Duration,
}

impl Timeouts {
    /// USB timings from `msm_ssphy_qmp_init`, DP from
    /// `qmp_v3_configure_dp_phy`.
    pub const LINUX: Self = Self {
        usb: Bound::new(ms(1), us(1)),
        power_up: Duration::ZERO,
        dp_pll: Bound::new(ms(10), us(500)),
        dp_ready: Bound::new(ms(10), us(500)),
        dp_retrigger: ms(2),
    };
}

/// USB analogue programming and deadlines.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// PHY version.
    pub layout: Layout,
    /// Prevalidated program.
    pub program: UsbProgram<'a>,
    /// Hardware bounds.
    pub timeouts: Timeouts,
}
impl<'a> Config<'a> {
    /// Generic v3 PHY register tables and timing.
    pub const V3: Self = Self {
        layout: Layout::V3,
        program: UsbProgram::V3(&[]),
        timeouts: Timeouts {
            power_up: us(10),
            ..Timeouts::LINUX
        },
    };
    /// An externally supplied program and the vendor timing.
    pub const fn new(program: &'a [Write]) -> Self {
        Self {
            layout: Layout::V3,
            program: UsbProgram::Custom(program),
            timeouts: Timeouts::LINUX,
        }
    }
    /// The SM8850's PHY, USB only. `program` is `qcom,qmp-phy-init-seq`
    /// from the device tree, built with [`Write::new`].
    pub const fn sm8850(program: &'a [Write]) -> Self {
        Self {
            layout: Layout::SM8850,
            ..Self::new(program)
        }
    }
}

/// PHY owner lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No accesses.
    Attached,
    /// Acquiring resources or resetting the PHY.
    Reset,
    /// Common routing programmed or a power transition in progress.
    Configured,
    /// Active routing. DP AUX is ready on DP routes.
    Running,
    /// USB wake armed or idle with host power votes.
    Suspended(Wake),
    /// Power votes released.
    Stopped,
    /// A sequence failed. Stop before reusing the controller.
    Failed,
}
hw::staged! { State {Attached=>Attached,Reset=>Reset,Configured=>Configured,Running=>Running,Suspended=>Stopped,Stopped=>Stopped,Failed=>Failed} }

/// USB PCS wake status before acknowledgement. Preserve the raw status
/// because LFPS/RXTERM routing is implementation-dependent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u32);

/// Register handle for an ungated PCS. Mask the parent vector during
/// power transitions. If the clocks are already gated, use
/// [`Controller::resume`] to read and acknowledge instead.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    status: Reg<u32>,
    clear: Reg<u32>,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read the wake latch and pulse IRQ_CLEAR. A register read between
    /// the two writes flushes the first edge without a HAL in the IRQ path.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let raw = read(&self.mmio, self.status)?;
        if raw != 0 {
            self.mmio.write(self.clear, 1);
            read(&self.mmio, self.status)?;
            self.mmio.write(self.clear, 0);
        }
        Ok(Irq(raw))
    }
}

#[inline]
pub(crate) fn read(mmio: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let value = mmio.read(reg);
    if value == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(value)
    }
}

pub(crate) async fn vote(
    votes: &mut Votes,
    set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    resource: Resource,
    enable: bool,
) -> Result<()> {
    if votes
        .set(resource.id(), enable, async || set(resource, enable).await)
        .await
    {
        Ok(())
    } else {
        Err(Fault::Resource { resource, enable }.into())
    }
}

/// Power and routing state shared by the USB and DP consumers.
pub struct Controller<'a, M> {
    pub(crate) mmio: M,
    pub(crate) cfg: Config<'a>,
    pub(crate) state: State,
    pub(crate) route: Option<Route>,
    pub(crate) dp_link: Option<Link>,
    pub(crate) dp_clocks: Option<Clocks>,
    pub(crate) aux: usize,
    pub(crate) votes: Votes,
    started: bool,
}

impl<'a, M: Mmio> Controller<'a, M> {
    /// Attach without I/O. A USB program cannot touch the DP, common
    /// control, PCS reset, power, start or wake registers.
    pub fn new(mmio: M, cfg: Config<'a>) -> Result<Self> {
        let (UsbProgram::V3(entries) | UsbProgram::Custom(entries)) = cfg.program;
        if matches!(cfg.program, UsbProgram::V3(_)) && !cfg.layout.dp {
            return Err(Invalid::Program.into());
        }
        for entry in entries {
            if !cfg.layout.accepts(entry) {
                return Err(Invalid::Register(entry.reg.offset).into());
            }
        }
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            route: None,
            dp_link: None,
            dp_clocks: None,
            aux: 0,
            votes: Votes::new(),
            started: false,
        })
    }

    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current connector reservation, including when USB is suspended.
    pub const fn route(&self) -> Option<Route> {
        self.route
    }
    /// Retrieve the register handle after stopping.
    pub fn into_inner(self) -> M {
        self.mmio
    }

    /// Tell the owner of a running [`Mode::UsbCombo`] route that another
    /// driver starts or has stopped using two lanes for DP. While shared
    /// the route is [`Mode::ExternalDp`], so suspend, stop and a restart
    /// leave the common block, its reset and the DP half alone. Resume
    /// USB before sharing. Taking the block back works in every state and
    /// must wait until the other driver has stopped.
    /// linux: `dwc3_msm_set_dp_mode`, `PHY_USB_DP_CONCURRENT_MODE`.
    pub fn share_dp(&mut self, shared: bool) -> Result<()> {
        let Some(route) = &mut self.route else {
            return if shared {
                Err(Invalid::State.into())
            } else {
                Ok(())
            };
        };
        match (shared, route.mode) {
            (true, Mode::UsbCombo) if self.state == State::Running => {
                route.mode = Mode::ExternalDp;
            }
            (false, Mode::ExternalDp) => route.mode = Mode::UsbCombo,
            (true, Mode::ExternalDp) | (false, Mode::UsbCombo) => {}
            _ => return Err(Invalid::State.into()),
        }
        Ok(())
    }

    /// Clone the ungated PCS interrupt handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            mmio: self.mmio.clone(),
            status: self.cfg.layout.wake_status,
            clear: self.cfg.layout.wake_clear,
        }
    }

    /// Sample the USB PCS without sleeping.
    #[inline]
    pub fn usb_ready(&self) -> Result<bool> {
        if self.state != State::Running || !self.route.is_some_and(|r| r.mode.usb()) {
            return Err(Invalid::State.into());
        }
        let word = self.mmio.read(self.cfg.layout.status);
        if word.raw() == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(!word.is_set(r::PcsStatus::PHYSTATUS))
    }

    pub(crate) fn check(&self, reg: Reg<u32>, mask: u32, wanted: u32) -> Result<()> {
        let got = read(&self.mmio, reg)? & mask;
        if got != wanted {
            return Err(Fault::Readback {
                offset: reg.offset,
                wanted,
                got,
            }
            .into());
        }
        Ok(())
    }

    async fn power(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        target: usize,
    ) -> Result<()> {
        let domain = self.cfg.layout.domain;
        if domain && target == ON {
            vote(&mut self.votes, set, Resource::Domain, true).await?;
        }
        for &resource in &RESOURCES[..target] {
            vote(&mut self.votes, set, resource, true).await?;
        }
        for &resource in RESOURCES[target..].iter().rev() {
            vote(&mut self.votes, set, resource, false).await?;
        }
        if domain && target != ON {
            vote(&mut self.votes, set, Resource::Domain, false).await?;
        }
        Ok(())
    }

    // linux: msm_ssphy_qmp_dp_combo_reset. Do not glitch a shared
    // display. Keep track of the exact lines held across a failed vote.
    async fn reset(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        mode: Mode,
    ) -> Result<()> {
        if mode != Mode::ExternalDp {
            vote(&mut self.votes, set, Resource::GlobalReset, true).await?;
        }
        vote(&mut self.votes, set, Resource::UsbReset, true).await?;
        self.deassert(set).await
    }

    async fn deassert(&mut self, set: &mut impl AsyncFnMut(Resource, bool) -> bool) -> Result<()> {
        vote(&mut self.votes, set, Resource::UsbReset, false).await?;
        vote(&mut self.votes, set, Resource::GlobalReset, false).await
    }

    // linux: usb_qmp_update_portselect_phymode, qmp_combo_com_init.
    fn mux(&self, h: &(impl Barrier + ?Sized), route: Route) -> Result<()> {
        let m = &self.mmio;
        if route.mode == Mode::ExternalDp {
            let mode = read(m, r::DP_COM_PHY_MODE_CTRL)? & 3;
            let select = read(m, r::DP_COM_TYPEC_CTRL)?;
            let port = if select & r::SW_PORTSELECT_MX != 0 {
                select
            } else {
                read(m, r::DP_COM_TYPEC_STATUS)?
            };
            if mode != route.mode.bits() || (port ^ route.orientation.port()) & 1 != 0 {
                return Err(Unsupported::Route.into());
            }
        } else {
            m.write(r::DP_COM_POWER_DOWN_CTRL, 1);
            if route.mode.usb() {
                m.write(self.cfg.layout.power_down, 1);
            }
            h.fence(Fence::Full);
            if self.cfg.layout.pulse {
                m.write(r::DP_COM_SW_RESET, 1);
                m.write(r::DP_COM_SW_RESET, 0);
            }
            m.write(
                r::DP_COM_RESET_OVRD_CTRL,
                r::SW_DPPHY_RESET
                    | r::SW_DPPHY_RESET_MUX
                    | r::SW_USB3PHY_RESET
                    | r::SW_USB3PHY_RESET_MUX,
            );
            m.write(r::DP_COM_TYPEC_CTRL, route.orientation.port());
            m.write(r::DP_COM_PHY_MODE_CTRL, route.mode.bits());
            self.check(r::DP_COM_PHY_MODE_CTRL, 3, route.mode.bits())?;
            self.check(r::DP_COM_TYPEC_CTRL, 3, route.orientation.port())?;
            m.write(r::DP_COM_RESET_OVRD_CTRL, route.mode.held());
            m.write(r::DP_COM_SWI_CTRL, read(m, r::DP_COM_SWI_CTRL)? & !3);
            h.fence(Fence::Full);
        }
        if route.mode.usb() {
            m.write(self.cfg.layout.power_down, 1);
        }
        h.fence(Fence::Full);
        Ok(())
    }

    async fn program_usb(&self, h: &(impl Hal + ?Sized)) {
        use tuning::{USB3_PCS, USB3_RX, USB3_SERDES, USB3_TX, apply};
        let program = match self.cfg.program {
            UsbProgram::Custom(entries) => entries,
            UsbProgram::V3(patches) => {
                apply(&self.mmio, USB3_SERDES, 0);
                for lane in 0..2 {
                    apply(&self.mmio, USB3_TX, lane);
                }
                for lane in 0..2 {
                    apply(&self.mmio, USB3_RX, lane);
                }
                apply(&self.mmio, USB3_PCS, 0);
                patches
            }
        };
        for write in program {
            self.mmio.write(write.reg, write.value);
            wait::delay(h, write.delay).await;
        }
        wait::delay(h, self.cfg.timeouts.power_up).await;
    }

    async fn wait_usb(&self, h: &(impl hw::Sleep + Diag + ?Sized)) -> Result<()> {
        wait::bit(
            h,
            Wait::Usb,
            &self.mmio,
            self.cfg.layout.status,
            r::PcsStatus::PHYSTATUS,
            false,
            self.cfg.timeouts.usb,
        )
        .await?;
        Ok(())
    }

    /// Power, reset and route the PHY. A USB mode brings up the PCS. A
    /// local DP mode also programs AUX without starting the link.
    /// linux: `msm_ssphy_qmp_init`, `qmp_combo_dp_init`.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        route: Route,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if route.mode.dp_lanes() != 0 && !self.cfg.layout.dp {
            return Err(Unsupported::Dp.into());
        }
        self.route = Some(route);
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.power(set, ON).await?;
            self.reset(set, route.mode).await?;
            self.started = true;
            self.mux(h, route)?;
            enter(h, &mut self.state, State::Configured);
            if route.mode.usb() {
                self.program_usb(h).await;
            }
            if route.mode != Mode::ExternalDp {
                self.mmio.write(r::DP_COM_SW_RESET, 0);
            }
            if route.mode.usb() {
                self.mmio.write(self.cfg.layout.sw_reset, 0);
                self.mmio.write(self.cfg.layout.start, 3);
                h.fence(Fence::Full);
                self.wait_usb(h).await?;
            }
            if route.mode.dp_lanes() != 0 {
                self.init_aux()?;
            }
            Ok(())
        }
        .await;
        if result.is_ok() {
            enter(h, &mut self.state, State::Running);
        } else {
            // linux: msm_ssphy_qmp_init fail path. Keep the primary error.
            hw::ignore(h, Wait::Release, self.release(h, set).await);
            enter(h, &mut self.state, State::Failed);
        }
        result
    }

    /// linux: `msm_ssusb_qmp_clr_lfps_rxterm_int`.
    fn clear_wake(&self, h: &(impl Barrier + ?Sized)) {
        self.mmio.write(self.cfg.layout.wake_clear, 1);
        h.fence(Fence::DmaWrite);
        self.mmio.write(self.cfg.layout.wake_clear, 0);
    }

    /// linux: `msm_ssusb_qmp_enable_autonomous`. Preserve unrelated bits
    /// and verify the enables before dropping the clocks.
    fn autonomous(&self, h: &(impl Barrier + ?Sized), wake: Wake, on: bool) -> Result<()> {
        let m = &self.mmio;
        if on {
            self.clear_wake(h);
        } else {
            m.write(self.cfg.layout.clamp, 1);
        }
        let old = read(m, self.cfg.layout.autonomous)?;
        let next = if on { wake } else { Wake::HostIdle }.autonomous(old);
        m.write(self.cfg.layout.autonomous, next);
        if on {
            m.write(self.cfg.layout.clamp, 0);
        } else {
            self.clear_wake(h);
        }
        self.check(self.cfg.layout.autonomous, 0x13, next & 0x13)?;
        self.check(self.cfg.layout.clamp, 1, u32::from(!on))
    }

    /// Connected bus suspend or an idle host. Use `stop` for a
    /// disconnected peripheral. An active DP link retains the clocks.
    /// linux: `msm_ssphy_qmp_set_suspend`.
    pub async fn suspend(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        wake: Wake,
    ) -> Result<()> {
        if self.state != State::Running || !self.route.is_some_and(|r| r.mode.usb()) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configured);
        let result = async {
            if wake == Wake::HostIdle {
                self.mmio.write(self.cfg.layout.power_down, 0);
                self.check(self.cfg.layout.power_down, 1, 0)?;
            } else {
                self.autonomous(h, wake, true)?;
            }
            h.fence(Fence::DmaWrite);
            if self.dp_link.is_none() {
                self.power(set, RAILS).await?;
            }
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Suspended(wake)
            } else {
                State::Failed
            },
        );
        result
    }

    /// Restore USB clocks, acknowledge autonomous wake and verify PCS
    /// readiness. Returns the latched source from before the clear pulse.
    /// linux: `msm_ssphy_qmp_set_suspend`.
    pub async fn resume(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<Irq> {
        let State::Suspended(wake) = self.state else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configured);
        let result = async {
            self.power(set, ON).await?;
            let irq = if wake == Wake::HostIdle {
                self.mmio.write(self.cfg.layout.power_down, 1);
                Irq(0)
            } else {
                let raw = read(&self.mmio, self.cfg.layout.wake_status)?;
                self.autonomous(h, wake, false)?;
                Irq(raw)
            };
            h.fence(Fence::DmaWrite);
            self.wait_usb(h).await?;
            Ok(irq)
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }

    // linux: qmp_combo_usb_power_off, qmp_combo_com_exit. Never touch
    // the common reset or the DP PHY when another owner controls the mux.
    async fn release(
        &mut self,
        h: &(impl Barrier + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.deassert(set).await?;
        if let Some(route) = self.route
            && self.started
        {
            self.power(set, ON).await?;
            self.disable_dp(set).await?;
            if route.mode.usb() {
                self.mmio.write(self.cfg.layout.autonomous, 0);
                self.mmio.write(self.cfg.layout.clamp, 1);
                self.clear_wake(h);
                if route.mode == Mode::UsbCombo {
                    // linux: msm_ssphy_qmp_set_suspend, cable disconnect.
                    self.mmio.write(r::DP_COM_PHY_MODE_CTRL, r::USB3_MODE);
                }
                self.mmio.write(self.cfg.layout.sw_reset, 1);
                self.mmio.write(self.cfg.layout.start, 0);
                self.mmio.write(self.cfg.layout.power_down, 0);
            }
            if route.mode != Mode::ExternalDp {
                self.mmio.write(r::DP_COM_SW_RESET, 1);
                self.mmio.write(r::DP_COM_POWER_DOWN_CTRL, 0);
            }
            h.fence(Fence::Full);
            self.started = false;
        }
        self.power(set, 0).await?;
        self.route = None;
        Ok(())
    }

    /// Drop external claims after permanent removal without accessing
    /// the PHY. First isolate both local clients and synchronize wake
    /// IRQs. Resolve interrupted votes in removal-safe callbacks. Retry
    /// this operation on failure before discarding the providers.
    pub async fn release_removed(
        &mut self,
        h: &(impl Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Failed);
        self.started = false;
        self.route = None;
        self.dp_link = None;
        self.disable_dp(set).await?;
        self.deassert(set).await?;
        self.power(set, 0).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Quiesce both local clients and release the votes. Retryable after
    /// cancellation or a partially failed release.
    pub async fn stop(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let result = self.release(h, set).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}
