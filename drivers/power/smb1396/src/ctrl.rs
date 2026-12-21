//! Coupled charge-pump control and status.
use crate::{
    Error, Fault, Invalid, Irq, Limits, Plan, Pump, Request, Result, Status, Wait,
    device::Device,
    regs::{
        CFG_OVP_IGNORE_UVLO, DIV2_CURRENT, DIV2_EN_ILIM_DET, EN_SLAVE, INPUT_USB_IN, INPUT_WLS_IN,
        MISC_SL_SWITCH_EN, PERPH0_SOVP_CFG0,
    },
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{Paced, delay},
};
use spmi::Spmi;
/// Timing parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// TEMP pin settling after changing switching phase.
    pub phase: Duration,
    /// Switcher reset pulse.
    pub toggle: Duration,
    /// Recommended interval for the caller's taper worker.
    pub taper: Duration,
}

impl Timeouts {
    /// linux: smb1398_div2_cp_get_master_isns, smb1398_toggle_switcher,
    /// smb1398_taper_work.
    pub const LINUX: Self = Self {
        phase: ms(20),
        toggle: us(20),
        taper: ms(500),
    };
}
/// One divide-by-two path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// QPNP slave ID for the primary pump.
    pub primary: u8,
    /// Additional slave ID for a parallel pump.
    pub secondary: Option<u8>,
    /// Per-converter limits.
    pub limits: Limits,
    /// Hardware delays.
    pub timeouts: Timeouts,
}

/// Individual silicon revisions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Primary revision register four.
    pub primary: u8,
    /// Parallel pump revision register four.
    pub secondary: Option<u8>,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register accesses.
    New,
    /// Configuration in progress, stop after interruption.
    Updating,
    /// Configured, switchers off.
    Idle,
    /// Software permits switching.
    Enabled,
    /// Shared TEMP mux in use.
    Sensing,
    /// Local access blocked.
    Suspended,
    /// Switches disabled.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Updating => Configured,
        Idle => Configured,
        Enabled => Running,
        Sensing => Running,
        Suspended => Stopped,
        Stopped => Stopped,
    }
}
/// Coupled power path. Hard input budgets are independent of trim.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) primary: Device,
    pub(crate) secondary: Option<Device>,
    detected: Option<Detected>,
    pub(crate) state: State,
    pub(crate) plan: Plan,
    last: [Option<Status>; 2],
    latched: Irq,
    ilim: Option<u8>,
    pub(crate) phase: Option<u8>,
    pub(crate) binding: Option<(charger::secondary::Grant, Plan)>,
}
impl Controller {
    /// Validate both logical slave IDs and the electrical envelope.
    pub fn new(cfg: Config) -> Result<Self> {
        if Some(cfg.primary) == cfg.secondary
            || !cfg.limits.valid()
            || cfg.timeouts.phase.is_zero()
            || cfg.timeouts.toggle.is_zero()
        {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            cfg,
            primary: Device::new(cfg.primary)?,
            secondary: cfg.secondary.map(Device::new).transpose()?,
            detected: None,
            state: State::New,
            plan: Plan::OFF,
            last: [None; 2],
            latched: Irq::default(),
            ilim: None,
            phase: None,
            binding: None,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Detected silicon revisions.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Last completed setting. `None` while hardware state is uncertain.
    pub const fn plan(&self) -> Option<Plan> {
        if matches!(self.state, State::New | State::Updating) {
            None
        } else {
            Some(self.plan)
        }
    }
    /// Last successful status read, including during suspend.
    pub const fn cached(&self, pump: Pump) -> Option<Status> {
        self.last[pump as usize]
    }
    fn active(&self) -> Result<()> {
        if !matches!(self.state, State::Idle | State::Enabled) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn device(&self, which: Pump) -> Result<Device> {
        match which {
            Pump::Primary => Ok(self.primary),
            Pump::Secondary => self.secondary.ok_or_else(|| Invalid::Secondary.into()),
        }
    }
    pub(crate) fn commit(&mut self, h: &(impl Diag + ?Sized), plan: Plan) {
        self.plan = plan;
        enter(
            h,
            &mut self.state,
            if plan.enabled() {
                State::Enabled
            } else {
                State::Idle
            },
        );
    }
    /// Read the revision of every participating pump before modifying
    /// either device. Quiesce the path and apply per-revision OVP.
    pub async fn start(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let primary = self.primary.revision(b, h).await?;
        let secondary = if let Some(dev) = self.secondary {
            Some(dev.revision(b, h).await?)
        } else {
            None
        };
        let rev = Detected { primary, secondary };
        enter(h, &mut self.state, State::Updating);
        self.off(b, h).await?;
        if let (Some(dev), Some(v)) = (self.secondary, secondary) {
            dev.init(b, h, v, false).await?;
        }
        self.primary.init(b, h, primary, true).await?;
        self.last = [None; 2];
        self.detected = Some(rev);
        self.commit(h, Plan::OFF);
        Ok(rev)
    }
    async fn peer(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        on: bool,
    ) -> Result<()> {
        let value = if on { EN_SLAVE } else { 0 };
        self.primary
            .set(b, h, MISC_SL_SWITCH_EN, EN_SLAVE, value)
            .await?;
        if self.primary.get(b, h, MISC_SL_SWITCH_EN).await? & EN_SLAVE != value {
            return Err(Fault::Readback(self.cfg.primary).into());
        }
        Ok(())
    }
    /// Revoke the primary's permission for the secondary first.
    /// After an I/O error recover the bus before retrying shutdown.
    async fn off(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.peer(b, h, false).await?;
        self.primary.switch(b, h, false).await?;
        if let Some(dev) = self.secondary {
            dev.switch(b, h, false).await?;
        }
        Ok(())
    }
    /// Read the six contiguous switcher status registers and both IRQ pages.
    pub async fn status(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        pump: Pump,
    ) -> Result<Status> {
        self.active()?;
        let sample = self.device(pump)?.status(b, h).await?;
        self.last[pump as usize] = Some(sample);
        Ok(sample)
    }
    /// Record all parent-latched bits before acknowledging them. No bus I/O.
    #[inline]
    pub const fn on_irq(&mut self, lines: Irq) {
        self.latched = self.latched.union(lines);
    }
    /// Consume raw latched lines, independent of live status reads.
    #[inline]
    pub fn take_irqs(&mut self) -> Irq {
        core::mem::take(&mut self.latched)
    }
    fn check_status(status: Status) -> Result<()> {
        if status.protection() != 0 {
            return Err(Fault::Protection(status.protection()).into());
        }
        if !status.available() || status.inputs & (INPUT_USB_IN | INPUT_WLS_IN) == 0 {
            return Err(Invalid::Source.into());
        }
        Ok(())
    }
    /// Program the DACs before allowing additional switches. Revoke a
    /// departing secondary before increasing the primary's share. A zero
    /// vote or a budget below the minimum disables the entire path.
    /// linux: smb1398_div2_cp_ilim_vote_cb, smb1398_div2_cp_slave_disable_vote_cb.
    pub async fn apply(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        request: Request,
    ) -> Result<Plan> {
        self.active()?;
        let next = self.cfg.limits.plan(request, self.secondary.is_some())?;
        if next.enabled() {
            let status = self.status(b, h, Pump::Primary).await?;
            if let Err(e) = Self::check_status(status) {
                if self.plan.enabled() {
                    self.disable(b, h).await?;
                }
                return Err(e);
            }
            if next.dual() {
                let second = self.status(b, h, Pump::Secondary).await?;
                if second.protection() != 0 {
                    if self.plan.enabled() {
                        self.disable(b, h).await?;
                    }
                    return Err(Fault::Protection(second.protection()).into());
                }
            }
        }
        if self.plan == next {
            return Ok(next);
        }
        enter(h, &mut self.state, State::Updating);
        let outcome = self.program(b, h, self.plan, next).await;
        if let Err(e) = outcome {
            if matches!(e, Error::Device(Fault::Readback(_))) {
                self.off(b, h).await?;
                self.commit(h, Plan::OFF);
            }
            return Err(e);
        }
        self.commit(h, next);
        Ok(next)
    }
    async fn program(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        previous: Plan,
        next: Plan,
    ) -> Result<()> {
        if !next.enabled() {
            return self.off(b, h).await;
        }
        if previous.dual() && !next.dual() {
            self.peer(b, h, false).await?;
            self.device(Pump::Secondary)?.switch(b, h, false).await?;
        }
        if next.primary_ua != previous.primary_ua {
            self.primary.limit(b, h, next.primary_ua).await?;
        }
        if next.dual() && next.secondary_ua != previous.secondary_ua {
            self.device(Pump::Secondary)?
                .limit(b, h, next.secondary_ua)
                .await?;
        }
        if !previous.enabled() {
            self.primary.switch(b, h, true).await?;
        }
        if next.dual() && !previous.dual() {
            self.peer(b, h, true).await?;
            self.device(Pump::Secondary)?.switch(b, h, true).await?;
        }
        Ok(())
    }
    /// Confirm software enable and real hardware switching on every
    /// requested stage. The caller supplies the source's startup bound.
    pub async fn wait_switching(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        bound: Bound,
    ) -> Result<Status> {
        if self.state != State::Enabled {
            return Err(Invalid::State.into());
        }
        let mut poll = Paced::start(h, Wait::Switching, bound);
        loop {
            let status = self.status(b, h, Pump::Primary).await?;
            Self::check_status(status)?;
            if status.switching() && status.paired() == self.plan.dual() {
                if !self.plan.dual() {
                    return Ok(poll.ready(status));
                }
                let peer = self.status(b, h, Pump::Secondary).await?;
                if peer.protection() != 0 {
                    return Err(Fault::Protection(peer.protection()).into());
                }
                if peer.switching() {
                    return Ok(poll.ready(status));
                }
            }
            poll.not_yet(status.mode).await?;
        }
    }
    /// Withdraw both software switch enables, keeping the chip configured.
    pub async fn disable(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.active()?;
        enter(h, &mut self.state, State::Updating);
        self.off(b, h).await?;
        self.commit(h, Plan::OFF);
        Ok(())
    }
    /// Cycle the switcher without generating spurious limiter IRQs.
    /// linux: smb1398_toggle_switcher.
    pub async fn toggle(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Enabled {
            return Err(Invalid::State.into());
        }
        let status = self.status(b, h, Pump::Primary).await?;
        Self::check_status(status)?;
        self.ilim = Some(self.primary.get(b, h, DIV2_CURRENT).await? & DIV2_EN_ILIM_DET);
        enter(h, &mut self.state, State::Updating);
        self.primary
            .set(b, h, DIV2_CURRENT, DIV2_EN_ILIM_DET, 0)
            .await?;
        self.off(b, h).await?;
        delay(h, self.cfg.timeouts.toggle).await;
        self.program(b, h, Plan::OFF, self.plan).await?;
        self.restore_ilim(b, h).await?;
        self.commit(h, self.plan);
        Ok(())
    }
    async fn restore_ilim(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if let Some(value) = self.ilim {
            self.primary
                .set(b, h, DIV2_CURRENT, DIV2_EN_ILIM_DET, value)
                .await?;
            self.ilim = None;
        }
        Ok(())
    }
    /// Block bus accesses without changing converter permissions.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.active()?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Restore access after the parent bus resumes. Refresh status
    /// before acting on retained data.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.commit(h, self.plan);
        Ok(())
    }
    /// Revoke both switchers and clear UVLO after a disconnect. Also
    /// recovers interrupted configuration and sensor operations. With the
    /// path stopped, start again before accepting further votes.
    /// linux: smb1398_shutdown, smb1398_toggle_uvlo.
    pub async fn stop(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        match self.state {
            State::New | State::Stopped => return Ok(()),
            State::Suspended => return Err(Invalid::State.into()),
            _ => {}
        }
        enter(h, &mut self.state, State::Updating);
        self.off(b, h).await?;
        self.restore_ilim(b, h).await?;
        self.release_pin(b, h).await?;
        for value in [CFG_OVP_IGNORE_UVLO, 0] {
            self.primary
                .set(b, h, PERPH0_SOVP_CFG0, CFG_OVP_IGNORE_UVLO, value)
                .await?;
        }
        self.detected = None;
        self.binding = None;
        self.last = [None; 2];
        self.plan = Plan::OFF;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
