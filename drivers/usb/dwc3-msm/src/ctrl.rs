//! Power votes, role handoff, cold reset and power-event IRQs.
use crate::{
    Bandwidth, Error, Fault, Invalid, Notice, Quirks, Result, Revision, Role, Session, Suspend,
    Wait, regs as r,
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Fence, Hal, Mmio, Sleep,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait,
};

/// Bounded checks and minimum delays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Core reset assertion.
    pub reset: Duration,
    /// Delay at each transition of the PIPE clock mux.
    pub mux: Duration,
    /// DBM soft reset assertion.
    pub dbm_reset: Duration,
    /// DBM endpoint reset, only one active.
    pub single_reset: Duration,
    /// DBM endpoint reset, multiple active.
    pub shared_reset: Duration,
    /// Wait for explicit PIPE suspend.
    pub p3: Bound,
    /// Wait for UTMI suspend.
    pub l2: Bound,
    /// Outstanding wrapper writes to the GSI doorbell.
    pub gsi_idle: Bound,
}
impl Timeouts {
    /// linux: `dwc3_msm_resume`, `dwc3_msm_power_collapse_por`,
    /// `dwc3_msm_block_reset`, `msm_dwc3_reset_dbm_ep` and
    /// `dwc3_msm_prepare_suspend`. Use a paced 1.5 ms budget for the
    /// vendor GSI handler's 1500-read loop.
    pub const LINUX: Self = Self {
        reset: ms(1),
        mux: us(2),
        dbm_reset: ms(1),
        single_reset: us(10),
        shared_reset: ms(1),
        p3: Bound::new(ms(5), us(5)),
        l2: Bound::new(ms(5), us(5)),
        gsi_idle: Bound::new(us(1500), us(1)),
    };
}

/// Wrapper options. The caller owns all provider handles, frequencies,
/// interconnect paths, DMA mappings and PHY tuning.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Core revision for the link registers.
    pub revision: Revision,
    /// Match the properties supplied to the core.
    pub quirks: Quirks,
    /// A DBM 1.5 block accompanies this controller.
    pub dbm: bool,
    /// Timing policy.
    pub timeouts: Timeouts,
}

impl Config {
    /// Single port with the optional DBM disabled.
    #[must_use]
    pub const fn new(revision: Revision) -> Self {
        Self {
            revision,
            quirks: Quirks::NONE,
            dbm: false,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// A caller-owned provider or child. Apply the requested change
/// atomically from the wrapper's perspective. Return false on a failed
/// change with unchanged state. Absent optional providers succeed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Vote all interconnect paths, release all on disable.
    Bandwidth,
    /// Reference clock.
    Xo,
    /// USB3 power domain and core memory retention.
    Gdsc,
    /// Active-high core reset.
    CoreReset,
    /// Always-on clock during retained suspend.
    Sleep,
    /// Interface clock.
    Iface,
    /// Optional network-on-chip clocks, in provider order.
    Noc,
    /// Set the requested rate and enable. Return to reference rate
    /// before disabling.
    CoreClock,
    /// UTMI clock.
    Utmi,
    /// Bus aggregation clock.
    BusAggr,
    /// Start / stop USB 2 PHY with the requested data role.
    HsPhy,
    /// Start / stop the PIPE PHY using the negotiated route.
    SsPhy,
    /// Optional external redriver.
    Redriver,
    /// Initialize the core and event ring. Exit after stopping the role.
    Dwc3,
    /// Request source VBUS for legacy host mode. The Type-C power owner
    /// can accept this without changing a separately negotiated power role.
    Vbus,
    /// Select core role and gather the handoff. Quiesce the role on release.
    Port,
    /// Start / stop xHCI or the gadget. Disable offload before stopping.
    Transport,
    /// Unmask / mask and synchronize the power-event interrupt.
    PowerIrq,
    /// Unmask / mask and synchronize the child interrupt.
    CoreIrq,
    /// Optional CPU latency vote.
    Latency,
    /// Enter / leave bus suspend, draining all pending events. Reject if
    /// the gadget is unconfigured or the link is busy.
    Quiesced,
    /// Set / clear UTMI autonomous suspend using the actual line state.
    HsSleep,
    /// Set / clear PIPE autonomous suspend.
    SsSleep,
    /// Arm / disarm external wake IRQs. Use [`crate::wake::Pins`]
    /// for either PDC lines or the combined PHY IRQs.
    WakeRouting,
}

/// One bounded operation on an external resource. Resolve interrupted
/// requests on the next call, in whichever direction it specifies.
/// Providers should test their own claim before taking or releasing
/// a shared reference and finish any pending hardware handoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// Which resource.
    pub resource: Resource,
    /// Enable, assert or enter, or release when false.
    pub enable: bool,
    /// Data role, orientation and lane assignment.
    pub session: Session,
    /// Rate point for [`Resource::CoreClock`] and [`Resource::Bandwidth`].
    pub bandwidth: Bandwidth,
    /// Wake policy during entry, retention and resume.
    pub sleep: Option<Suspend>,
}

/// Lifecycle state. After interruption finish [`Controller::stop`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed, no power votes.
    Attached,
    /// Cold start.
    Reset,
    /// Core initialized.
    Configured,
    /// Transport running.
    Running,
    /// Entering retention.
    Suspending,
    /// Clocks gated, sleep and domain votes retained.
    Suspended,
    /// Powering back up.
    Resuming,
    /// Releasing providers.
    Stopping,
    /// No votes.
    Stopped,
    /// Failed. Retry stop.
    Failed,
}
hw::staged! {State{
    Attached=>Attached, Reset=>Reset, Configured=>Configured, Running=>Running,
    Suspending=>Running, Suspended=>Stopped, Resuming=>Configured, Stopping=>Stopped,
    Stopped=>Stopped, Failed=>Failed,
}}

/// Synchronizable, copyable power event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    epoch: u64,
    /// Acknowledged event bits.
    pub events: u32,
    /// Decoded effects.
    pub notice: Notice,
}

/// Thin IRQ side, usable only with the interface clock ungated.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    epoch: u64,
    revision: Revision,
}

fn in_u3(m: &impl Mmio, revision: Revision) -> Result<bool> {
    let reg = if revision == Revision::Usb3 {
        r::GDBGLTSSM
    } else {
        r::LINK_GDBGLTSSM
    };
    Ok((r::read(m, reg)? >> 22) & 15 == 3)
}

fn take_irq(m: &impl Mmio, revision: Revision, epoch: u64) -> Result<Irq> {
    let events = r::status(m)?.raw() & r::EVENTS;
    let both = r::Power::IN_P3.mask() | r::Power::OUT_P3.mask();
    let u3 = events & both == both && in_u3(m, revision)?;
    if events != 0 {
        r::ack(m, events)?;
    }
    Ok(Irq {
        epoch,
        events,
        notice: Notice::decode(events, u3),
    })
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge only owned W1C bits. Simultaneous P3
    /// edges require sampling the live LTSSM. No HAL access or sleep.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take_irq(&self.mmio, self.revision, self.epoch)
    }
}

/// Configure an optional AHB2PHY block while its configuration clock
/// is enabled. linux: `dwc3_msm_power_collapse_por`.
pub fn configure_bridge(h: &(impl Barrier + ?Sized), m: &impl Mmio) -> Result<()> {
    if r::read(m, r::TOP_CFG)? != 0x11 {
        r::update(m, r::TOP_CFG, u32::MAX, 0x11)?;
        h.fence(Fence::Full);
    }
    Ok(())
}

/// Has firmware left the USB interface usable? The register is a TCSR
/// word of its own. Ask before [`Controller::start`]: nothing in the core
/// answers while this is false. linux: `dwc3_msm_power_collapse_por`.
pub fn interface_enabled(tcsr: &impl Mmio) -> Result<bool> {
    Ok(r::read(tcsr, r::USB_INT_DYN_EN_DIS)? == 0xf)
}

/// Single owner of one wrapper and its acquired resource set.
pub struct Controller<M> {
    pub(crate) mmio: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) session: Option<Session>,
    pub(crate) sleep: Option<Suspend>,
    pub(crate) bandwidth: Bandwidth,
    pub(crate) p3: bool,
    pub(crate) epoch: u64,
    pub(crate) boost: bool,
    votes: Votes,
    registers_live: bool,
    dbm_reset: Option<crate::dbm::Pulse>,
}

impl<M: Mmio> Controller<M> {
    /// No I/O. The mapping starts at the xHCI window.
    #[must_use]
    pub const fn new(mmio: M, cfg: Config) -> Self {
        Self {
            mmio,
            cfg,
            state: State::Attached,
            session: None,
            sleep: None,
            bandwidth: Bandwidth::Nominal,
            p3: false,
            epoch: 0,
            boost: true,
            votes: Votes::new(),
            registers_live: false,
            dbm_reset: None,
        }
    }

    /// Current lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active or transitioning role.
    #[must_use]
    pub const fn session(&self) -> Option<Session> {
        self.session
    }
    /// Last observed P3 indication.
    #[must_use]
    pub const fn in_p3(&self) -> bool {
        self.p3
    }
    /// Return the mapping after stop.
    pub fn into_inner(self) -> M {
        self.mmio
    }

    /// Split the power handler from the controller owner. Install a fresh
    /// handler after every role start and suspend attempt. Synchronize the
    /// parent and deliver queued events before suspending or switching.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            mmio: self.mmio.clone(),
            epoch: self.epoch,
            revision: self.cfg.revision,
        }
    }

    /// Apply deferred P3 state. Forward the other effects to the child.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Notice {
        if self.state != State::Running || irq.epoch != self.epoch {
            return Notice::decode(0, false);
        }
        self.update(irq.notice)
    }
    fn update(&mut self, notice: Notice) -> Notice {
        if let Some(p3) = notice.p3 {
            self.p3 = p3;
        }
        notice
    }

    pub(crate) fn drain(&mut self) -> Result<Notice> {
        let irq = take_irq(&self.mmio, self.cfg.revision, self.epoch)?;
        Ok(self.update(irq.notice))
    }

    /// linux: `DWC3_CONTROLLER_CONNDONE_EVENT` on v1.5 and later.
    pub fn connected(&self) -> Result<()> {
        if self.state != State::Running || self.session.is_none_or(|s| s.role != Role::Device) {
            return Err(Invalid::State.into());
        }
        let bit = r::Power::OUT_L1.mask();
        r::update(&self.mmio, r::PWR_EVNT_IRQ_MASK, bit, bit)
    }

    pub(crate) const fn has(&self, resource: Resource) -> bool {
        matches!(self.votes.status(resource as u8), Some(true))
    }
    pub(crate) async fn set(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        if self.votes.status(resource as u8) == Some(enable) {
            return Ok(());
        }
        let request = Request {
            resource,
            enable,
            session: self.session.ok_or(Invalid::State)?,
            bandwidth: self.bandwidth,
            sleep: self.sleep,
        };
        if !self
            .votes
            .set(resource as u8, enable, async || op(request).await)
            .await
        {
            return Err(Fault::Resource { resource, enable }.into());
        }
        Ok(())
    }

    pub(crate) async fn group(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        items: &[Resource],
        enable: bool,
    ) -> Result<()> {
        for &resource in items {
            self.set(op, resource, enable).await?;
        }
        Ok(())
    }

    /// Enable or release the performance vote from a caller's periodic
    /// load sample. The selected level persists through retention.
    pub async fn performance(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        boost: bool,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.set(op, Resource::Latency, boost).await?;
        self.boost = boost;
        Ok(())
    }

    // linux: dwc3_msm_power_collapse_por. When only UTMI is wired,
    // select the UTMI clock and synthesize PIPE PHY status.
    async fn select_mux(&self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let gate = r::PIPE_UTMI_CLK_DIS;
        let select = r::PIPE_UTMI_CLK_SEL | r::PIPE3_PHYSTATUS_SW;
        r::update(&self.mmio, r::GENERAL_CFG, gate, gate)?;
        wait::delay(h, self.cfg.timeouts.mux).await;
        r::update(&self.mmio, r::GENERAL_CFG, select, select)?;
        wait::delay(h, self.cfg.timeouts.mux).await;
        r::update(&self.mmio, r::GENERAL_CFG, gate, 0)
    }

    // linux: dwc3_otg_start_host and dwc3_otg_start_peripheral.
    pub(crate) fn sleep_mode(&self, host: bool) -> Result<()> {
        let enabled = host && !self.cfg.quirks.contains(Quirks::DIS_ENBLSLPM);
        let set = if enabled { u32::MAX } else { 0 };
        r::update(&self.mmio, r::GUSB2PHYCFG, r::ENBLSLPM, set)?;
        r::update(&self.mmio, r::GUCTL1, r::L1_SUSP_THRLD_EN_FOR_HOST, set)
    }

    // linux: dwc3_otg_start_host. A core reset clears all of these.
    fn host_setup(&self) -> Result<()> {
        let m = &self.mmio;
        let q = self.cfg.quirks;
        if q.contains(Quirks::DIS_SENDING_CM_L1) {
            r::update(m, r::GUSB2PHYCFG, r::USB2_SUSPHY, r::USB2_SUSPHY)?;
        }
        if self.cfg.revision.host_retry() {
            r::update(m, r::GUCTL1, r::IP_GAP_ADD_ON_MASK, r::IP_GAP_ADD_ON)?;
            let bit = r::USB20_RETRY_DISABLE;
            r::update(m, r::GUCTL3, bit, bit)?;
        }
        if q.contains(Quirks::RESUME_OPMODE) {
            let bit = r::RESUME_OPMODE_HS_HOST;
            r::update(m, r::GUCTL1, bit, bit)?;
        }
        if q.contains(Quirks::EUSB2) {
            r::update(m, r::GUSB2PHYCFG, r::EUSB2OPMODE, r::EUSB2OPMODE)?;
        }
        Ok(())
    }

    fn override_vbus(&self, present: bool, super_speed: bool) -> Result<()> {
        let set = if present { u32::MAX } else { 0 };
        r::update(&self.mmio, r::HS_PHY_CTRL, r::UTMI_OTG_VBUS_VALID, set)?;
        if super_speed {
            r::update(&self.mmio, r::SS_PHY_CTRL, r::LANE0_PWR_PRESENT, set)?;
        }
        Ok(())
    }

    async fn cold_start(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        session: Session,
    ) -> Result<()> {
        use Resource as R;
        self.group(op, &[R::Bandwidth, R::Xo, R::Gdsc, R::CoreReset], true)
            .await?;
        wait::delay(h, self.cfg.timeouts.reset).await;
        self.set(op, R::CoreReset, false).await?;
        self.set(op, R::Sleep, true).await?;
        self.clocks_on(op).await?;

        let ss = session.route.super_speed();
        if !ss {
            self.select_mux(h).await?;
        }
        self.set(op, R::HsPhy, true).await?;
        if ss {
            self.set(op, R::SsPhy, true).await?;
        }
        self.set(op, R::Dwc3, true).await?;
        self.registers_live = true;
        enter(h, &mut self.state, State::Configured);

        self.p3 = ss && in_u3(&self.mmio, self.cfg.revision)?;
        let bit = r::Power::IN_P3.mask();
        r::ack(&self.mmio, r::EVENTS)?;
        r::update(
            &self.mmio,
            r::PWR_EVNT_IRQ_MASK,
            r::EVENTS,
            if ss { bit } else { 0 },
        )?;
        let host = session.role == Role::Host;
        if !host {
            self.override_vbus(true, ss)?;
        }
        self.set(op, R::Redriver, true).await?;
        if host {
            self.set(op, R::Vbus, true).await?;
        } else if self.cfg.dbm {
            crate::dbm::reset(
                h,
                &self.mmio,
                &mut self.dbm_reset,
                self.cfg.timeouts.dbm_reset,
            )
            .await?;
        }
        self.set(op, R::Port, true).await?;
        self.sleep_mode(host)?;
        if host {
            self.host_setup()?;
        }
        if ss && self.cfg.revision == Revision::Usb31A170 {
            // linux: DWC3_USB31_REVISION_170A Gen2/Gen1 U3 exit response clocks.
            r::update(&self.mmio, r::LU3LFPSRXTIM, 0xff_00ff, 0x06_0005)?;
        }
        self.set(op, R::Transport, true).await?;
        if ss && host && !self.cfg.quirks.contains(Quirks::DIS_U3_SUSPHY) {
            r::update(&self.mmio, r::GUSB3PIPECTL, r::USB3_SUSPHY, r::USB3_SUSPHY)?;
        }
        self.group(op, &[R::PowerIrq, R::CoreIrq, R::Latency], true)
            .await
    }

    /// Bring up clocks, PHYs, the core and one child from complete power
    /// collapse. On failure unwind votes in reverse dependency order.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        session: Session,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.epoch = self.epoch.wrapping_add(1);
        self.session = Some(session);
        self.bandwidth = Bandwidth::Nominal;
        self.boost = true;
        enter(h, &mut self.state, State::Reset);
        if let Err(e) = self.cold_start(h, op, session).await {
            // linux: dwc3_otg_start_host, preserve the failed child request.
            hw::ignore(h, Wait::Release, self.release(h, op).await);
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    fn clear_role(&self) -> Result<()> {
        let s = self.session.ok_or(Invalid::State)?;
        r::update(&self.mmio, r::PWR_EVNT_IRQ_MASK, r::EVENTS, 0)?;
        if s.role == Role::Device {
            self.override_vbus(false, s.route.super_speed())?;
            if self.cfg.dbm {
                r::update(&self.mmio, r::GENERAL_CFG, r::DBM_EN, 0)?;
            }
        }
        if s.route.super_speed() {
            r::update(
                &self.mmio,
                r::GUSB3PIPECTL,
                r::USB3_SUSPHY | r::DISRXDETU3,
                0,
            )?;
        }
        Ok(())
    }

    async fn release(
        &mut self,
        h: &(impl Barrier + Sleep + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        use Resource as R;
        self.group(
            op,
            &[
                R::Latency,
                R::CoreIrq,
                R::PowerIrq,
                R::Vbus,
                R::Transport,
                R::Port,
            ],
            false,
        )
        .await?;
        let clear = if self.registers_live {
            // A cancelled block reset still needs clocks through the
            // remaining hold time and the release readback.
            match crate::dbm::finish(h, &self.mmio, &mut self.dbm_reset).await {
                Ok(()) => self.clear_role(),
                Err(Error::Gone) => {
                    // The child cannot have started before this pulse.
                    self.dbm_reset = None;
                    Err(Error::Gone)
                }
                Err(e) => return Err(e),
            }
        } else {
            Ok(())
        };
        self.registers_live = false;
        self.group(op, &[R::Redriver, R::Dwc3, R::SsPhy, R::HsPhy], false)
            .await?;
        h.fence(Fence::Full);
        if self.votes.status(R::CoreReset as u8) != Some(false) {
            // Even a cancelled assertion may have just reached hardware.
            wait::delay(h, self.cfg.timeouts.reset).await;
        }
        self.group(
            op,
            &[
                R::BusAggr,
                R::Utmi,
                R::CoreClock,
                R::Noc,
                R::Iface,
                R::CoreReset,
                R::Gdsc,
                R::Sleep,
                R::Xo,
                R::Bandwidth,
            ],
            false,
        )
        .await?;
        self.session = None;
        self.p3 = false;
        clear
    }

    /// Quiesce the child and release all resources. Retry after a
    /// rejected release. An interrupted transition can also finish here.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = async {
            let mut gone = false;
            if self.sleep.is_some() {
                match self.restore(op, false).await {
                    Ok(_) => {}
                    Err(Error::Gone) if self.sleep.is_none() => gone = true,
                    Err(e) => return Err(e),
                }
            }
            self.release(h, op).await?;
            if gone {
                return Err(Error::Gone);
            }
            Ok(())
        }
        .await;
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

    /// Release provider claims after permanent removal. The caller
    /// must isolate DMA and mask and synchronize all interrupt lines
    /// beforehand. Each callback must be safe without MMIO and release
    /// just the software claim, including any interrupted request. Retry
    /// this operation with the same bindings after an error.
    pub async fn release_removed(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        use Resource as R;
        enter(h, &mut self.state, State::Failed);
        self.registers_live = false;
        self.dbm_reset = None;
        self.group(
            op,
            &[R::WakeRouting, R::SsSleep, R::HsSleep, R::Quiesced],
            false,
        )
        .await?;
        self.sleep = None;
        self.release(h, op).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// A disconnect collapses power. A role or route change tears down
    /// the previous child before powering up the new assignment.
    pub async fn switch(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        next: Option<Session>,
    ) -> Result<()> {
        if next == self.session && matches!(self.state, State::Running | State::Suspended) {
            return Ok(());
        }
        if !matches!(self.state, State::Attached | State::Stopped) {
            self.stop(h, op).await?;
        }
        if let Some(s) = next {
            self.start(h, op, s).await?;
        }
        Ok(())
    }

    /// Cold restart after an error with the current data role preserved.
    pub async fn restart(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        let s = self.session.ok_or(Invalid::State)?;
        self.stop(h, op).await?;
        self.start(h, op, s).await
    }
}
