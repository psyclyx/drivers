//! Coupled LCD bias control and fault policy.
//! linux: drivers/regulator/qpnp-lcdb-regulator.c.
use crate::{
    Error, Fault, Invalid, Outputs, Profile, Rail, Result, Status, Voltages, Wait,
    error::bus,
    regs::{
        BST_OUTPUT_VOLTAGE_MASK, DIS_PULLDOWN_BIT, EN_ILIM_BIT, EN_NCP_VOUT_SYMMETRY_BIT,
        EN_PS_BIT, HWEN_RDY_BIT, INT_RT_STATUS, LCDB_AUTO_TOUCH_WAKE_CTL, LCDB_BST_OUTPUT_VOLTAGE,
        LCDB_BST_PD_CTL, LCDB_BST_SS_CTL, LCDB_BST_VREG_OK_CTL, LCDB_CONFIG_SEL, LCDB_ENABLE_CTL1,
        LCDB_LDO_FORCE_PD_CTL, LCDB_LDO_OUTPUT_VOLTAGE, LCDB_LDO_PD_CTL, LCDB_LDO_SOFT_START_CTL,
        LCDB_LDO_VREG_OK_CTL, LCDB_MODULE_RDY, LCDB_NCP_OUTPUT_VOLTAGE, LCDB_NCP_PD_CTL,
        LCDB_NCP_SOFT_START_CTL, LCDB_NCP_VREG_OK_CTL, LCDB_PS_CTL, LCDB_PWRUP_PWRDN_CTL,
        LCDB_REVISION3, LCDB_STS1, LDO_FORCE_PD_EN_BIT, LDO_FORCE_PD_MODE, MODULE_EN_BIT,
        MODULE_RDY_BIT, PD_STRENGTH_BIT, PWRDN_DELAY_MASK, PWRUP_CONFIG_SEL_MASK, PWRUP_DELAY_MASK,
        SC_ERROR_RT_STS_BIT, SET_OUTPUT_VOLTAGE_MASK, SOFT_START_MASK, VREG_OK_RT_STS_BIT,
    },
    wire,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{Paced, delay},
};
use spmi::{Peripheral, Spmi};

/// Fixed delays and short-circuit monitoring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum time from module off to enable.
    pub off_on: Duration,
    /// Duration of forced LDO pull-down.
    pub discharge: Duration,
    /// Delay after startup before the first voltage step.
    pub ramp_start: Duration,
    /// Delay between subsequent steps.
    pub ramp_step: Duration,
    /// Confirm the short-circuit signal.
    pub confirm: Duration,
    /// Delay after discharging a shorted load.
    pub restart: Duration,
    /// Quiet interval to reset the retry count.
    pub quiet: Duration,
}

impl Timeouts {
    /// linux: qpnp_lcdb_regulator_register, qpnp_lcdb_disable,
    /// qpnp_lcdb_enable, qpnp_lcdb_sc_irq_handler, qpnp_lcdb_handle_sc_event.
    pub const LINUX: Self = Self {
        off_on: ms(20),
        discharge: ms(10),
        ramp_start: ms(10),
        ramp_step: ms(1),
        confirm: ms(2),
        restart: ms(10),
        quiet: ms(1000),
    };
}
/// Enable and short-circuit retry counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum number of VREG_OK probes.
    pub ready: u8,
    /// Allowed restarts before latching off.
    pub short: u8,
}

impl Retries {
    /// linux: qpnp_lcdb_enable, LCDB_SC_CNT_MAX.
    pub const LINUX: Self = Self {
        ready: 10,
        short: 10,
    };
}
/// Timing codes in boost, LDO, NCP order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timings {
    /// Soft start registers.
    pub soft: [u8; 3],
    /// VREG_OK debounce registers.
    pub debounce: [u8; 3],
}

impl Timings {
    /// Sum the three startup delays and three comparator debounce times.
    /// linux: qpnp_lcdb_enable.
    pub fn ready(self, retries: Retries) -> Bound {
        let start = |reg: u8| [0u64, 500, 1000, 2000][usize::from(reg & 3)];
        let debounce = |reg: u8| [2u64, 4, 16, 32][usize::from(reg & 3)];
        let poll = us(self.soft.into_iter().map(start).sum::<u64>()
            + self.debounce.into_iter().map(debounce).sum::<u64>());
        Bound::new(
            poll.saturating_mul(u32::from(retries.ready.saturating_sub(1))),
            poll,
        )
    }
}
/// PM6150L module settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// QPNP module.
    pub page: Peripheral,
    /// Boost margin above the higher magnitude.
    pub headroom_uv: u32,
    /// Enable stepped startup and live changes.
    pub ramp: bool,
    /// Fixed intervals.
    pub timeouts: Timeouts,
    /// Probe and restart limits.
    pub retries: Retries,
}

impl Config {
    /// PM6150L defaults. Select the voltage ramp to suit the panel.
    pub const fn pm6150l(page: Peripheral) -> Self {
        Self {
            page,
            headroom_uv: 150_000,
            ramp: false,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// Power-on configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Revision registers three and four.
    pub revision: [u8; 2],
    /// Handoff voltages.
    pub voltages: Voltages,
    /// Firmware left module enabled.
    pub enabled: bool,
    /// Handoff timing codes.
    pub timings: Timings,
    /// Negative output tracked the LDO.
    pub symmetric: bool,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware state.
    New,
    /// Both outputs off.
    Idle,
    /// Transition in progress or interrupted.
    Changing,
    /// Outputs enabled.
    Active,
    /// External touch-wake enable armed.
    Wake,
    /// Output locked off after repeated shorts.
    Locked,
    /// Discharged and released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Idle => Configured,
        Changing => Configured,
        Active => Running,
        Wake => Stopped,
        Locked => Failed,
        Stopped => Stopped,
    }
}
/// Short-circuit worker result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Line inactive or transient.
    Spurious,
    /// Bias recovered.
    Restarted,
    /// Retry limit reached.
    Locked,
}

/// The PM6150L wake profile, in hardware write order.
/// linux: qpnp_lcdb_ttw_enter.
pub(crate) const WAKE: [(u8, u8); 8] = [
    (LCDB_BST_SS_CTL, 0x44),
    (LCDB_NCP_SOFT_START_CTL, 0),
    (LCDB_LDO_SOFT_START_CTL, 0),
    (LCDB_PWRUP_PWRDN_CTL, 0),
    (LCDB_BST_VREG_OK_CTL, 0),
    (LCDB_BST_PD_CTL, DIS_PULLDOWN_BIT),
    (LCDB_LDO_PD_CTL, DIS_PULLDOWN_BIT),
    (LCDB_NCP_PD_CTL, DIS_PULLDOWN_BIT),
];
/// One shared sequencer with one short-circuit history.
pub struct Controller {
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    target: Option<Outputs>,
    symmetric: bool,
    timings: Timings,
    wake: Option<[u8; 8]>,
    off: Option<Instant>,
    last_short: Option<Instant>,
    shorts: u8,
    locked: bool,
}
impl Controller {
    /// Validate local settings. No I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.retries.ready == 0 || cfg.timeouts.quiet.is_zero() {
            return Err(Invalid::Timing.into());
        }
        if !(150_000..=wire::MAX_BOOST - 4_000_000).contains(&cfg.headroom_uv) {
            return Err(Invalid::Voltage.into());
        }
        Ok(Self {
            cfg,
            state: State::New,
            detected: None,
            target: None,
            symmetric: false,
            timings: Timings {
                soft: [0; 3],
                debounce: [0; 3],
            },
            wake: None,
            off: None,
            last_short: None,
            shorts: 0,
            locked: false,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware snapshot.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Last requested pair, including while in touch wake.
    pub const fn target(&self) -> Option<Outputs> {
        self.target
    }
    /// Currently effective timing, outside touch wake.
    pub const fn timings(&self) -> Timings {
        self.timings
    }
    async fn reg(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized), r: u8) -> Result<u8> {
        self.cfg.page.byte(b, h, r).await.map_err(bus)
    }
    async fn set(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        r: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if !self
            .cfg
            .page
            .update_checked(b, h, r, mask, value)
            .await
            .map_err(bus)?
        {
            return Err(Fault::Readback(r).into());
        }
        Ok(())
    }
    /// Read all status bytes without clearing interrupt latches.
    pub async fn status(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Status> {
        let mut values = [0; 6];
        self.cfg
            .page
            .read(b, h, LCDB_STS1, &mut values)
            .await
            .map_err(bus)?;
        Ok(Status::decode(self.reg(b, h, INT_RT_STATUS).await?, values))
    }
    /// Read physical voltage selectors, including a hardware-tracked NCP.
    pub async fn voltages(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Voltages> {
        Ok(Voltages::decode(
            self.reg(b, h, LCDB_BST_OUTPUT_VOLTAGE).await?,
            self.reg(b, h, LCDB_LDO_OUTPUT_VOLTAGE).await?,
            self.reg(b, h, LCDB_NCP_OUTPUT_VOLTAGE).await?,
        ))
    }
    async fn timing(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<Timings> {
        Ok(Timings {
            soft: [
                self.reg(b, h, LCDB_BST_SS_CTL).await?,
                self.reg(b, h, LCDB_LDO_SOFT_START_CTL).await?,
                self.reg(b, h, LCDB_NCP_SOFT_START_CTL).await?,
            ],
            debounce: [
                self.reg(b, h, LCDB_BST_VREG_OK_CTL).await?,
                self.reg(b, h, LCDB_LDO_VREG_OK_CTL).await?,
                self.reg(b, h, LCDB_NCP_VREG_OK_CTL).await?,
            ],
        })
    }
    /// Adopt firmware selectors and timing before arming the sequencer.
    /// linux: qpnp_lcdb_hw_init.
    pub async fn start(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let mut revision = [0; 2];
        self.cfg
            .page
            .read(b, h, LCDB_REVISION3, &mut revision)
            .await
            .map_err(bus)?;
        let ctl = self.reg(b, h, LCDB_ENABLE_CTL1).await?;
        if ctl & HWEN_RDY_BIT != 0 {
            return Err(Fault::External.into());
        }
        let enabled = ctl & MODULE_EN_BIT != 0;
        let voltages = self.voltages(b, h).await?;
        let timings = self.timing(b, h).await?;
        let symmetric =
            self.reg(b, h, LCDB_NCP_OUTPUT_VOLTAGE).await? & EN_NCP_VOUT_SYMMETRY_BIT != 0;
        if !enabled {
            self.set(b, h, LCDB_MODULE_RDY, MODULE_RDY_BIT, MODULE_RDY_BIT)
                .await?;
        }
        let detected = Detected {
            revision,
            voltages,
            enabled,
            timings,
            symmetric,
        };
        if self.locked && enabled {
            enter(h, &mut self.state, State::Changing);
            self.power_off(b, h).await?;
        }
        self.detected = Some(detected);
        self.timings = timings;
        self.symmetric = symmetric;
        self.target = Some(voltages.outputs);
        enter(
            h,
            &mut self.state,
            if self.locked {
                State::Locked
            } else if enabled {
                State::Active
            } else {
                State::Idle
            },
        );
        Ok(detected)
    }

    /// Apply a complete set of optional trim overrides, only while off.
    /// Validate all requested settings before touching any register.
    pub async fn configure(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        profile: Profile,
    ) -> Result<()> {
        if self.state != State::Idle {
            return Err(Invalid::State.into());
        }
        let banks = profile.banks()?;
        let mut target = self.target.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Changing);
        if let Some(code) = profile.up {
            self.set(
                b,
                h,
                LCDB_PWRUP_PWRDN_CTL,
                PWRUP_DELAY_MASK,
                (code as u8) << 2,
            )
            .await?;
        }
        if let Some(code) = profile.down {
            self.set(b, h, LCDB_PWRUP_PWRDN_CTL, PWRDN_DELAY_MASK, code as u8)
                .await?;
        }
        if let Some(sequence) = profile.sequence {
            self.set(b, h, LCDB_CONFIG_SEL, PWRUP_CONFIG_SEL_MASK, sequence)
                .await?;
        }
        if let Some(value) = profile.wake {
            self.set(b, h, LCDB_AUTO_TOUCH_WAKE_CTL, 0x0f, value.bits())
                .await?;
        }
        if let Some(skip) = profile.skip {
            self.set(b, h, LCDB_PS_CTL, EN_PS_BIT | 7, skip.bits())
                .await?;
        }
        for stage in banks {
            if let Some(pull) = stage.settings.pull {
                self.set(
                    b,
                    h,
                    stage.pull,
                    DIS_PULLDOWN_BIT | PD_STRENGTH_BIT,
                    pull.bits(),
                )
                .await?;
            }
            if let Some(code) = stage.code {
                self.set(
                    b,
                    h,
                    stage.limit,
                    EN_ILIM_BIT | stage.mask,
                    EN_ILIM_BIT | code,
                )
                .await?;
                if let Some(secondary) = stage.secondary {
                    self.set(b, h, secondary, stage.mask, code).await?;
                }
            }
            if let Some(soft) = stage.settings.soft_start {
                self.set(b, h, stage.soft, SOFT_START_MASK, soft as u8)
                    .await?;
            }
        }
        if let Some(symmetric) = profile.symmetry
            && symmetric != self.symmetric
        {
            // Initialize the independent selector before releasing tracking.
            let code = wire::output(target.ldo, target.ldo)
                .ok_or(Invalid::Voltage)?
                .selector as u8;
            self.set(
                b,
                h,
                LCDB_NCP_OUTPUT_VOLTAGE,
                EN_NCP_VOUT_SYMMETRY_BIT | SET_OUTPUT_VOLTAGE_MASK,
                code | if symmetric {
                    EN_NCP_VOUT_SYMMETRY_BIT
                } else {
                    0
                },
            )
            .await?;
            self.symmetric = symmetric;
            target.ncp = target.ldo;
        }
        self.timings = self.timing(b, h).await?;
        self.target = Some(target);
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
    /// Select one rail within an inclusive interval. In symmetry mode
    /// either request sets the magnitude of both rails.
    pub async fn set_voltage(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        rail: Rail,
        min_uv: u32,
        max_uv: u32,
    ) -> Result<regulator::Selection> {
        let selected = wire::output(min_uv, max_uv).ok_or(Invalid::Voltage)?;
        let mut target = self.target.ok_or(Invalid::State)?;
        if rail == Rail::Ldo || self.symmetric {
            target.ldo = selected.uv;
        }
        if rail == Rail::Ncp || self.symmetric {
            target.ncp = selected.uv;
        }
        self.set_outputs(b, h, target).await?;
        Ok(selected)
    }
    /// Set exact voltages. Raise the common boost before increasing either
    /// output. Only lower it after both magnitudes have fallen far enough.
    pub async fn set_outputs(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        target: Outputs,
    ) -> Result<()> {
        let old = self.state;
        if !matches!(old, State::Idle | State::Active) {
            return Err(Invalid::State.into());
        }
        if self.symmetric && target.ldo != target.ncp {
            return Err(Invalid::Symmetry.into());
        }
        target.voltages(self.cfg.headroom_uv)?;
        let present = self.voltages(b, h).await?;
        enter(h, &mut self.state, State::Changing);
        self.ramp(b, h, present, target, self.cfg.ramp && old == State::Active)
            .await?;
        self.target = Some(target);
        enter(h, &mut self.state, old);
        Ok(())
    }
    async fn program(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        old: Voltages,
        new: Voltages,
    ) -> Result<()> {
        let [boost, ldo, ncp] = new.codes()?;
        if new.boost > old.boost {
            self.set(
                b,
                h,
                LCDB_BST_OUTPUT_VOLTAGE,
                BST_OUTPUT_VOLTAGE_MASK,
                boost,
            )
            .await?;
        }
        if old.outputs.ldo != new.outputs.ldo {
            self.set(b, h, LCDB_LDO_OUTPUT_VOLTAGE, SET_OUTPUT_VOLTAGE_MASK, ldo)
                .await?;
        }
        if !self.symmetric && old.outputs.ncp != new.outputs.ncp {
            self.set(b, h, LCDB_NCP_OUTPUT_VOLTAGE, SET_OUTPUT_VOLTAGE_MASK, ncp)
                .await?;
        }
        if new.boost < old.boost {
            self.set(
                b,
                h,
                LCDB_BST_OUTPUT_VOLTAGE,
                BST_OUTPUT_VOLTAGE_MASK,
                boost,
            )
            .await?;
        }
        Ok(())
    }
    /// Four steps cover the full 4–6 V range, including the pitch change.
    /// linux: qpnp_lcdb_set_voltage_step.
    async fn ramp(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        mut present: Voltages,
        target: Outputs,
        stepped: bool,
    ) -> Result<()> {
        for _ in 0..4 {
            let pair = if stepped {
                present.outputs.step(target)?
            } else {
                target
            };
            let next = pair.voltages(self.cfg.headroom_uv)?;
            self.program(b, h, present, next).await?;
            if pair == target {
                return Ok(());
            }
            present = next;
            delay(h, self.cfg.timeouts.ramp_step).await;
        }
        Err(Invalid::Voltage.into())
    }
    async fn ready(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Ready, self.timings.ready(self.cfg.retries));
        loop {
            let value = self.reg(b, h, INT_RT_STATUS).await?;
            if value & SC_ERROR_RT_STS_BIT != 0 {
                return Err(Fault::Short.into());
            }
            if value & VREG_OK_RT_STS_BIT != 0 {
                poll.ready(());
                return Ok(());
            }
            poll.not_yet(value).await?;
        }
    }
    /// Start both rails and confirm regulation. Revert to the off state
    /// after a startup timeout or short. linux: qpnp_lcdb_enable.
    pub async fn enable(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.locked {
            return Err(Invalid::Lockout.into());
        }
        if self.state == State::Active {
            return Ok(());
        }
        if !matches!(self.state, State::Idle | State::Wake) {
            return Err(Invalid::State.into());
        }
        let target = self.target.ok_or(Invalid::State)?;
        target.voltages(self.cfg.headroom_uv)?;
        enter(h, &mut self.state, State::Changing);
        self.exit_wake(b, h).await?;
        if let Some(off) = self.off {
            delay(
                h,
                off.saturating_add(self.cfg.timeouts.off_on).since(h.now()),
            )
            .await;
        }
        let present = self.voltages(b, h).await?;
        let initial = if self.cfg.ramp {
            target.start()
        } else {
            target
        };
        let initial = initial.voltages(self.cfg.headroom_uv)?;
        self.program(b, h, present, initial).await?;
        self.set(
            b,
            h,
            LCDB_ENABLE_CTL1,
            MODULE_EN_BIT | HWEN_RDY_BIT,
            MODULE_EN_BIT,
        )
        .await?;
        if let Err(e) = self.ready(b, h).await {
            if matches!(e, Error::Timeout { .. } | Error::Device(Fault::Short)) {
                self.power_off(b, h).await?;
                enter(h, &mut self.state, State::Idle);
            }
            return Err(e);
        }
        if initial.outputs != target {
            delay(h, self.cfg.timeouts.ramp_start).await;
            self.ramp(b, h, initial, target, true).await?;
        }
        enter(h, &mut self.state, State::Active);
        Ok(())
    }
    /// PMIC5 FORCE_PD_ENABLE_WA. Hold the LDO discharge override across
    /// the switch-off interval. A retry also releases an earlier override.
    async fn power_off(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        let force = LDO_FORCE_PD_MODE | LDO_FORCE_PD_EN_BIT;
        self.set(b, h, LCDB_LDO_FORCE_PD_CTL, force, force).await?;
        self.set(b, h, LCDB_ENABLE_CTL1, MODULE_EN_BIT | HWEN_RDY_BIT, 0)
            .await?;
        self.off = Some(h.now());
        delay(h, self.cfg.timeouts.discharge).await;
        self.set(b, h, LCDB_LDO_FORCE_PD_CTL, force, 0).await
    }
    /// Disable both stages. Keep the programmed setpoints for the next enable.
    pub async fn disable(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        match self.state {
            State::Idle | State::Locked => return Ok(()),
            State::Active | State::Wake => {}
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Changing);
        self.power_off(b, h).await?;
        self.exit_wake(b, h).await?;
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
    /// Switch from active bias to hardware-triggered touch wake.
    /// linux: qpnp_lcdb_ttw_enter.
    pub async fn touch_wake(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        let mut saved = [0; 8];
        for (i, (r, _)) in WAKE.into_iter().enumerate() {
            saved[i] = self.reg(b, h, r).await?;
        }
        self.wake = Some(saved);
        enter(h, &mut self.state, State::Changing);
        for (r, v) in WAKE {
            self.set(b, h, r, 0xff, v).await?;
        }
        self.set(
            b,
            h,
            LCDB_ENABLE_CTL1,
            MODULE_EN_BIT | HWEN_RDY_BIT,
            HWEN_RDY_BIT,
        )
        .await?;
        enter(h, &mut self.state, State::Wake);
        Ok(())
    }
    async fn exit_wake(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        let Some(saved) = self.wake else {
            return Ok(());
        };
        let enables = MODULE_EN_BIT | HWEN_RDY_BIT;
        if self.reg(b, h, LCDB_ENABLE_CTL1).await? & enables != 0 {
            self.set(b, h, LCDB_ENABLE_CTL1, enables, 0).await?;
            self.off = Some(h.now());
        }
        for ((r, _), v) in WAKE.into_iter().zip(saved) {
            self.set(b, h, r, 0xff, v).await?;
        }
        self.wake = None;
        Ok(())
    }
    /// Confirm a short, discharge both bias outputs and apply the restart
    /// budget. In wake mode restore the low-power profile after recovery.
    /// linux: qpnp_lcdb_sc_irq_handler, qpnp_lcdb_handle_sc_event.
    pub async fn on_irq(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Event> {
        if self.locked {
            return Ok(Event::Locked);
        }
        if !matches!(self.state, State::Active | State::Wake) {
            return Err(Invalid::State.into());
        }
        if self.reg(b, h, INT_RT_STATUS).await? & SC_ERROR_RT_STS_BIT == 0 {
            return Ok(Event::Spurious);
        }
        delay(h, self.cfg.timeouts.confirm).await;
        if self.reg(b, h, INT_RT_STATUS).await? & SC_ERROR_RT_STS_BIT == 0 {
            return Ok(Event::Spurious);
        }
        let wake = self.state == State::Wake;
        self.disable(b, h).await?;
        let now = h.now();
        if self
            .last_short
            .is_none_or(|prev| now.since(prev) > self.cfg.timeouts.quiet)
        {
            self.shorts = 0;
        }
        self.last_short = Some(now);
        if self.shorts >= self.cfg.retries.short {
            self.locked = true;
            enter(h, &mut self.state, State::Locked);
            return Ok(Event::Locked);
        }
        self.shorts += 1;
        delay(h, self.cfg.timeouts.restart).await;
        self.enable(b, h).await?;
        if wake {
            self.touch_wake(b, h).await?;
        }
        Ok(Event::Restarted)
    }
    /// Explicitly release a latched short after the quiet interval expires.
    /// A live fault keeps the lockout in effect.
    pub async fn clear_lockout(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Locked {
            return Err(Invalid::State.into());
        }
        if self
            .last_short
            .is_some_and(|t| h.now().since(t) < self.cfg.timeouts.quiet)
            || self.reg(b, h, INT_RT_STATUS).await? & SC_ERROR_RT_STS_BIT != 0
        {
            return Err(Invalid::Lockout.into());
        }
        self.locked = false;
        self.shorts = 0;
        self.last_short = None;
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
    /// Stop the converter, including after an interrupted transition.
    /// A protection lockout persists across stop and start.
    pub async fn stop(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if matches!(self.state, State::Active | State::Changing | State::Wake) {
            enter(h, &mut self.state, State::Changing);
            self.power_off(b, h).await?;
            self.exit_wake(b, h).await?;
        }
        self.target = None;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

/// One logical supply for the coupled LDO and negative charge pump.
/// Level one requests both previously configured magnitudes. Level zero
/// withdraws both. Recover the transport before withdrawing after an
/// interrupted transition. This stops the unit and requires a new start.
impl<B: Spmi> regulator::Level<B> for Controller {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<()> {
        match level {
            0 => match self.state {
                State::Changing => self.stop(b, h).await,
                State::Stopped => Ok(()),
                _ => self.disable(b, h).await,
            },
            1 => self.enable(b, h).await,
            _ => Err(Invalid::Level(level).into()),
        }
    }
}
