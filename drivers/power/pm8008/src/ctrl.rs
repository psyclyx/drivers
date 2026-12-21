//! Shared chip control, per-output votes and recovery.
//! linux: drivers/regulator/qcom_pm8008-regulator.c.
use crate::{
    Drive, Error, Fault, Invalid, Limits, Rail, Reading, Result, Unsupported, Wait,
    error::bus,
    regs::{
        CHIP_ENABLE_BIT, ENABLE_BIT, IGNORE_LDO_OCP_SHUTDOWN, LDO_ENABLE, LDO_MODE_CTL1,
        LDO_OCP_BROADCAST_EN_BIT, LDO_OCP_CTL1, LDO_PD_CTL, LDO_STATUS1, LDO_STEPPER_CTL,
        LDO_VSET_LB, MISC_CHIP_ENABLE, MISC_PAGE, MISC_SHUTDOWN_CTRL, MODE_PRIMARY_MASK,
        PM8008_SUBTYPE, REVID_PAGE, STRONG_PD_EN_BIT, VREG_OCP_BIT, VREG_OCP_STATUS_CLR,
        VREG_READY_BIT,
    },
    wire,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::us, wait::Paced};
use regulator::Settle;
use spmi::{Peripheral, Revision, Spmi};
/// Output startup timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Fixed overhead before the programmed ramp.
    pub startup: Duration,
}

impl Timeouts {
    /// linux: STARTUP_DELAY_USEC.
    pub const LINUX: Self = Self { startup: us(20) };
    /// linux: pm8008_regulator_enable. The polling period includes
    /// the rail's startup overhead and ramp from zero.
    pub const fn ready_bound(self, retries: Retries, uv: u32, stepper: u8) -> Bound {
        let period = self
            .startup
            .saturating_add(us(uv.div_ceil(wire::slew(stepper)) as u64));
        Bound::new(period.saturating_mul(retries.ready as u32), period)
    }
}
/// Output startup attempts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Number of ramp periods to wait.
    pub ready: u8,
}

impl Retries {
    /// linux: pm8008_regulator_enable.
    pub const LINUX: Self = Self { ready: 10 };
}
/// Logical QPNP routing and per-output policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Slave with REVID and MISC.
    pub chip_sid: u8,
    /// Slave with the regulator pages.
    pub ldo_sid: u8,
    /// Output limits in rail order.
    pub limits: [Limits; 7],
    /// Startup delay.
    pub timeouts: Timeouts,
    /// Startup attempts.
    pub retries: Retries,
}

impl Config {
    /// Linux driver defaults. Apply the platform's constraints to `limits`.
    pub fn linux(chip_sid: u8, ldo_sid: u8) -> Self {
        Self {
            chip_sid,
            ldo_sid,
            limits: Rail::ALL.map(Limits::linux),
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// Read-only chip information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// PMIC identification.
    pub revision: Revision,
    /// Raw slew control for each rail.
    pub stepper: [u8; 7],
}

impl Detected {
    /// Time between voltage changes for a particular rail.
    pub fn ramp(&self, rail: Rail, from_uv: u32, to_uv: u32) -> Duration {
        regulator::ramp_time(from_uv, to_uv, wire::slew(self.stepper[rail as usize]))
            .expect("nonzero slew")
    }
}
/// Last completed output configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// Requested output in µV.
    pub uv: u32,
    /// Software enable bit.
    pub enabled: bool,
    /// Primary mode field, including unknown firmware choices.
    pub primary: u8,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No I/O performed.
    New,
    /// Configuration and status available.
    Active,
    /// A hardware change is in progress.
    Updating,
    /// Cache access only.
    Suspended,
    /// Control handed back.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Active => Running,
        Updating => Configured,
        Suspended => Stopped,
        Stopped => Stopped,
    }
}
#[derive(Clone, Copy)]
enum Undo {
    Handoff,
    Byte(Peripheral, u8, u8, u8),
    // The source voltage remains until the low/high pair is observed.
    Voltage(Rail, Option<u32>),
    Enable(Rail),
}
/// One chip across two register banks. Only one update may be pending.
pub struct Controller {
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    settings: [Settings; 7],
    vote: bool,
    undo: Option<Undo>,
    settle: Settle,
    overcurrent: u8,
}
impl Controller {
    /// Validate addressing and ensure every output admits a legal setting.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.chip_sid >= 16
            || cfg.ldo_sid >= 16
            || cfg.chip_sid == cfg.ldo_sid
            || cfg.retries.ready == 0
            || Rail::ALL.into_iter().any(|rail| {
                let limits = cfg.limits[rail as usize];
                limits.select(rail, 0, u32::MAX).is_none()
                    || limits
                        .input_uv(limits.max_uv.min(Limits::linux(rail).max_uv))
                        .is_none()
            })
        {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            cfg,
            state: State::New,
            detected: None,
            settings: [Settings::default(); 7],
            vote: false,
            undo: None,
            settle: Settle::new(),
            overcurrent: 0,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Discovered chip and slew controls.
    pub const fn detected(&self) -> Option<&Detected> {
        self.detected.as_ref()
    }
    /// Current per-output policy.
    pub const fn limits(&self, rail: Rail) -> Limits {
        self.cfg.limits[rail as usize]
    }
    /// Last completed setting. During suspend, this is the regulator cache.
    /// During an interrupted update call `restore` first.
    pub const fn settings(&self, rail: Rail) -> Option<Settings> {
        if matches!(self.state, State::Active | State::Suspended) {
            Some(self.settings[rail as usize])
        } else {
            None
        }
    }
    /// Input voltage floors by [`crate::Supply`] index. Two rails sharing
    /// an input contribute the larger requirement. Ignore disabled rails.
    pub fn inputs(&self) -> Result<[u32; 5]> {
        self.inputs_with(None)
    }
    pub(crate) fn inputs_with(&self, proposed: Option<(Rail, Settings)>) -> Result<[u32; 5]> {
        let mut result = [0u32; 5];
        for rail in Rail::ALL {
            let cfg = match proposed {
                Some((r, next)) if r == rail => next,
                _ => self.settings(rail).ok_or(Invalid::State)?,
            };
            if cfg.enabled {
                let need = self.limits(rail).input_uv(cfg.uv).ok_or(Invalid::Voltage)?;
                let input = &mut result[rail.supply() as usize];
                *input = (*input).max(need);
            }
        }
        Ok(result)
    }
    fn misc(&self) -> Peripheral {
        Peripheral::new(self.cfg.chip_sid, MISC_PAGE).expect("checked slave")
    }
    fn page(&self, rail: Rail) -> Peripheral {
        Peripheral::new(self.cfg.ldo_sid, rail.page()).expect("checked slave")
    }
    fn active(&self) -> Result<&Detected> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        self.detected.as_ref().ok_or_else(|| Invalid::State.into())
    }
    fn begin(&mut self, h: &(impl Diag + ?Sized), undo: Undo) {
        self.undo = Some(undo);
        enter(h, &mut self.state, State::Updating);
    }
    fn commit(&mut self, h: &(impl Diag + ?Sized)) {
        debug_assert!(!self.settle.pending());
        self.undo = None;
        enter(h, &mut self.state, State::Active);
    }
    /// Identify the PMIC before writes. Adopt all firmware votes and
    /// primary modes. linux: pm8008_register_ldo, pm8008_chip_init_regulator.
    pub async fn start(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let id = Peripheral::new(self.cfg.chip_sid, REVID_PAGE).ok_or(Invalid::Config)?;
        let revision = Revision::read(b, h, id).await.map_err(bus)?;
        if revision.kind != Revision::PMIC || revision.subtype != PM8008_SUBTYPE {
            return Err(Unsupported::Part(revision.kind, revision.subtype).into());
        }
        let mut detected = Detected {
            revision,
            stepper: [0; 7],
        };
        let vote = self
            .misc()
            .byte(b, h, MISC_CHIP_ENABLE)
            .await
            .map_err(bus)?
            & CHIP_ENABLE_BIT
            != 0;
        let mut outputs = [Settings::default(); 7];
        for rail in Rail::ALL {
            let p = self.page(rail);
            let i = rail as usize;
            detected.stepper[i] = p.byte(b, h, LDO_STEPPER_CTL).await.map_err(bus)?;
            let mut window = [0; 7];
            p.read(b, h, LDO_VSET_LB, &mut window).await.map_err(bus)?;
            outputs[i] = Settings {
                uv: u32::from(u16::from_le_bytes([window[0], window[1]])) * 1000,
                primary: window[5] & MODE_PRIMARY_MASK,
                enabled: window[6] & ENABLE_BIT != 0,
            };
        }
        self.detected = Some(detected);
        self.vote = vote;
        self.settings = outputs;
        if !vote && outputs.iter().any(|v| v.enabled) {
            self.begin(h, Undo::Handoff);
            self.gate(b, h, true).await?;
        }
        self.commit(h);
        Ok(())
    }
    async fn gate(
        &self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        Self::update(
            b,
            h,
            self.misc(),
            MISC_CHIP_ENABLE,
            CHIP_ENABLE_BIT,
            u8::from(enable),
        )
        .await
    }
    async fn update(
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        p: Peripheral,
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if !p
            .update_checked(b, h, reg, mask, value)
            .await
            .map_err(bus)?
        {
            return Err(Fault::Field(p.address(reg)).into());
        }
        Ok(())
    }
    // Like update_checked, for fields whose old value was already
    // sampled for rollback or to decide whether a startup wait is due.
    async fn write_field(
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        p: Peripheral,
        reg: u8,
        mask: u8,
        next: u8,
    ) -> Result<()> {
        p.write(b, h, reg, &[next]).await.map_err(bus)?;
        if p.byte(b, h, reg).await.map_err(bus)? & mask != next & mask {
            return Err(Fault::Field(p.address(reg)).into());
        }
        Ok(())
    }
    fn other_votes(&self, rail: Rail) -> bool {
        self.vote
            || Rail::ALL
                .into_iter()
                .any(|r| r != rail && self.settings[r as usize].enabled)
    }
    /// Hold the master power gate independently of the LDO votes.
    /// Withdrawing this vote cannot shut off a live output.
    /// linux: pm8008_chip_aggregate.
    pub async fn vote_chip(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        self.active()?;
        if self.vote != enable {
            if !self.settings.iter().any(|x| x.enabled) {
                self.field(
                    b,
                    h,
                    self.misc(),
                    MISC_CHIP_ENABLE,
                    CHIP_ENABLE_BIT,
                    u8::from(enable),
                )
                .await?;
            }
            self.vote = enable;
        }
        Ok(())
    }
    /// Set one ordinary register field with cancellation recovery.
    async fn field(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        p: Peripheral,
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        let old = p.byte(b, h, reg).await.map_err(bus)?;
        let next = (old & !mask) | (value & mask);
        if old != next {
            self.begin(h, Undo::Byte(p, reg, mask, old));
            Self::write_field(b, h, p, reg, mask, next).await?;
            self.commit(h);
        }
        Ok(())
    }
    /// Program the primary mode without affecting secondary control bits.
    /// linux: pm8008_regulator_set_mode.
    pub async fn set_mode(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        mode: Drive,
    ) -> Result<()> {
        self.active()?;
        self.field(
            b,
            h,
            self.page(rail),
            LDO_MODE_CTL1,
            MODE_PRIMARY_MASK,
            mode.code(),
        )
        .await?;
        self.settings[rail as usize].primary = mode.code();
        Ok(())
    }
    /// Map the total load in µA to the requested drive mode.
    pub async fn set_load(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        ua: u32,
    ) -> Result<Drive> {
        let mode = self.limits(rail).drive(ua);
        self.set_mode(b, h, rail, mode).await?;
        Ok(mode)
    }
    /// Select pull-down strength while the output is off.
    pub async fn strong_pull_down(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        enable: bool,
    ) -> Result<()> {
        self.active()?;
        if self.settings[rail as usize].enabled {
            return Err(Invalid::Live.into());
        }
        self.field(
            b,
            h,
            self.page(rail),
            LDO_PD_CTL,
            STRONG_PD_EN_BIT,
            if enable { STRONG_PD_EN_BIT } else { 0 },
        )
        .await
    }
    /// Select which output broadcasts its overcurrent to the MISC page.
    pub async fn broadcast(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        enable: bool,
    ) -> Result<()> {
        self.active()?;
        self.field(
            b,
            h,
            self.page(rail),
            LDO_OCP_CTL1,
            LDO_OCP_BROADCAST_EN_BIT,
            if enable { LDO_OCP_BROADCAST_EN_BIT } else { 0 },
        )
        .await
    }
    /// Use the IRQ worker for OCP reporting, or restore the hardware shutdown
    /// action. Only request software handling when the worker is installed.
    /// linux: pm8008_chip_probe.
    pub async fn ocp_irq_mode(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        self.active()?;
        self.field(
            b,
            h,
            self.misc(),
            MISC_SHUTDOWN_CTRL,
            IGNORE_LDO_OCP_SHUTDOWN,
            if enable { IGNORE_LDO_OCP_SHUTDOWN } else { 0 },
        )
        .await
    }

    /// Query the hardware voltage setting in µV.
    pub async fn voltage(
        &self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
    ) -> Result<u32> {
        let cached = self.settings(rail).ok_or(Invalid::State)?;
        if self.state == State::Suspended {
            return Ok(cached.uv);
        }
        self.read_voltage(b, h, rail).await
    }
    async fn read_voltage(
        &self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
    ) -> Result<u32> {
        let mut pair = [0; 2];
        self.page(rail)
            .read(b, h, LDO_VSET_LB, &mut pair)
            .await
            .map_err(bus)?;
        Ok(u32::from(u16::from_le_bytes(pair)) * 1000)
    }
    /// Set VSET in whole millivolts and verify the actual register.
    /// linux: pm8008_write_voltage and pm8008_regulator_set_voltage_time.
    pub async fn set_voltage(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        min_uv: u32,
        max_uv: u32,
    ) -> Result<regulator::Selection> {
        let limits = self.limits(rail);
        let selection = limits
            .select(rail, min_uv, max_uv)
            .ok_or(Invalid::Voltage)?;
        let old = self.settings(rail).ok_or(Invalid::State)?;
        if self.state == State::Suspended {
            if (min_uv..=max_uv).contains(&old.uv)
                && let Some(current) = limits.select(rail, old.uv, old.uv)
            {
                return Ok(current);
            }
            return Err(Invalid::State.into());
        }
        if old.uv != selection.uv {
            self.begin(h, Undo::Voltage(rail, None));
            self.write_voltage(b, h, rail, old.uv, selection.uv).await?;
            self.settings[rail as usize].uv = selection.uv;
            self.commit(h);
        }
        Ok(selection)
    }
    // An incomplete low-byte-first write can leave a larger excursion
    // than the intended step. Extend the guard from the pre-write value
    // exactly once, even if recovery itself is later interrupted.
    fn observe_voltage(&mut self, actual: u32) -> Result<()> {
        if let Some(Undo::Voltage(rail, Some(from))) = self.undo {
            let detected = self.detected.as_ref().ok_or(Invalid::State)?;
            self.settle.arm(detected.ramp(rail, from, actual));
            self.undo = Some(Undo::Voltage(rail, None));
        }
        Ok(())
    }
    async fn write_voltage(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        from: u32,
        uv: u32,
    ) -> Result<()> {
        let mv = u16::try_from(uv / 1000).map_err(|_| Invalid::Voltage)?;
        if self.settings[rail as usize].enabled {
            let detected = self.detected.as_ref().ok_or(Invalid::State)?;
            self.settle.arm(detected.ramp(rail, from, uv));
            self.undo = Some(Undo::Voltage(rail, Some(from)));
        }
        self.page(rail)
            .write(b, h, LDO_VSET_LB, &mv.to_le_bytes())
            .await
            .map_err(bus)?;
        let actual = self.read_voltage(b, h, rail).await?;
        self.observe_voltage(actual)?;
        if actual != uv {
            return Err(Fault::Readback(rail.number()).into());
        }
        self.settle.finish(h).await;
        Ok(())
    }
    /// Read hardware mode, faults and ready. Record overcurrent until consumed.
    pub async fn status(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
    ) -> Result<Reading> {
        self.active()?;
        let p = self.page(rail);
        let enabled = p.byte(b, h, LDO_ENABLE).await.map_err(bus)? & ENABLE_BIT != 0;
        let status = p.byte(b, h, LDO_STATUS1).await.map_err(bus)?;
        if status & VREG_OCP_BIT != 0 {
            self.overcurrent |= rail.bit();
        }
        Ok(Reading::decode(enabled, status))
    }
    /// Change the per-rail vote. On startup timeout, remove just this vote.
    /// If a bus operation fails while `Updating`, recover the bus and call
    /// `restore`. linux: pm8008_regulator_enable, pm8008_regulator_disable.
    pub async fn set_enabled(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        enable: bool,
    ) -> Result<()> {
        let old = self.settings(rail).ok_or(Invalid::State)?;
        if old.enabled == enable {
            return Ok(());
        }
        self.active()?;
        if enable && self.limits(rail).select(rail, old.uv, old.uv).is_none() {
            return Err(Invalid::Voltage.into());
        }
        self.begin(h, Undo::Enable(rail));
        if let Err(e) = self.switch(b, h, rail, enable).await {
            if matches!(e, Error::Timeout { .. } | Error::Device(Fault::Current(_))) {
                self.restore(b, h).await?;
            }
            return Err(e);
        }
        self.settings[rail as usize].enabled = enable;
        self.commit(h);
        Ok(())
    }
    async fn switch(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        enable: bool,
    ) -> Result<()> {
        let p = self.page(rail);
        let sole = !self.other_votes(rail);
        if enable && sole {
            self.gate(b, h, true).await?;
        }
        if !enable {
            Self::update(b, h, p, LDO_ENABLE, ENABLE_BIT, 0).await?;
            if sole {
                self.gate(b, h, false).await?;
            }
            return Ok(());
        }
        let stepper = self.detected.as_ref().ok_or(Invalid::State)?.stepper[rail as usize];
        let bound = self.cfg.timeouts.ready_bound(
            self.cfg.retries,
            self.settings[rail as usize].uv,
            stepper,
        );
        let current = p.byte(b, h, LDO_ENABLE).await.map_err(bus)?;
        if current & ENABLE_BIT == 0 {
            self.settle.arm(bound.poll);
            Self::write_field(b, h, p, LDO_ENABLE, ENABLE_BIT, current | ENABLE_BIT).await?;
        }
        let mut poll = Paced::start(h, Wait::Ready(rail.number()), bound);
        self.settle.finish(h).await;
        loop {
            let status = p.byte(b, h, LDO_STATUS1).await.map_err(bus)?;
            if status & VREG_OCP_BIT != 0 {
                self.overcurrent |= rail.bit();
                return Err(Fault::Current(rail.number()).into());
            }
            if status & VREG_READY_BIT != 0 {
                return {
                    let _: () = poll.ready(());
                    Ok(())
                };
            }
            poll.not_yet(status).await?;
        }
    }
    /// Inspect every LDO on shared OCP. A completed detection survives
    /// cancellation or a later bus failure. linux: pm8008_ldo_cb.
    pub async fn on_irq(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<u8> {
        self.active()?;
        let mut seen = 0;
        for rail in Rail::ALL {
            let p = self.page(rail);
            if p.byte(b, h, LDO_STATUS1).await.map_err(bus)? & VREG_OCP_BIT == 0 {
                continue;
            }
            seen |= rail.bit();
            self.overcurrent |= rail.bit();
            let original = p.byte(b, h, LDO_OCP_CTL1).await.map_err(bus)? & !VREG_OCP_STATUS_CLR;
            self.begin(h, Undo::Byte(p, LDO_OCP_CTL1, VREG_OCP_STATUS_CLR, 0));
            p.write(b, h, LDO_OCP_CTL1, &[original | VREG_OCP_STATUS_CLR])
                .await
                .map_err(bus)?;
            p.write(b, h, LDO_OCP_CTL1, &[original])
                .await
                .map_err(bus)?;
            self.commit(h);
        }
        Ok(seen)
    }
    /// Take accumulated overcurrent bits from status, startup and IRQ service.
    pub fn take_overcurrent(&mut self) -> u8 {
        core::mem::take(&mut self.overcurrent)
    }
    /// Return to the last completed update after quiescing the bus.
    /// Maintain the old and proposed input floors until this succeeds.
    /// Retrying a cancelled restore preserves outstanding ramp deadlines.
    pub async fn restore(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        match self.undo.ok_or(Invalid::State)? {
            Undo::Handoff => self.gate(b, h, true).await?,
            Undo::Byte(p, reg, mask, old) => Self::update(b, h, p, reg, mask, old).await?,
            Undo::Voltage(rail, _) => {
                let old = self.settings[rail as usize].uv;
                let current = self.read_voltage(b, h, rail).await?;
                self.observe_voltage(current)?;
                self.settle.finish(h).await;
                if current != old {
                    self.write_voltage(b, h, rail, current, old).await?;
                }
            }
            Undo::Enable(rail) => {
                self.settle.finish(h).await;
                self.switch(b, h, rail, self.settings[rail as usize].enabled)
                    .await?;
            }
        }
        self.commit(h);
        Ok(())
    }
    /// Restrict access to cached configuration while the adapter sleeps.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.active()?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Resume with retained register state.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Active);
        Ok(())
    }
    /// Release control without interrupting consumers. Withdraw any votes
    /// and restore the hardware OCP policy first if the next owner requires it.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.active()?;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
