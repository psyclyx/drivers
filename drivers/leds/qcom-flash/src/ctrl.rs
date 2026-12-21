//! MVFLASH settings, current arbitration and interrupt worker.
//! linux: drivers/leds/leds-qpnp-flash-v2.c.
use crate::{
    Budget, Channel, Error, Fault, Input, Invalid, Mitigation, Plan, Power, Profile, Request,
    Result, Status, Strobe, Unsupported, Wait,
    error::bus,
    profile::Field,
    regs::{
        BOB_THM_OVERLOAD, CHGR_MITIGATION_EN_MASK, CURRENT_MASK, EN_LED_CTRL, FLASH_HW_STROBE_MASK,
        FLASH_SUBTYPE_4CH_VAL, FLASH_TYPE_VAL, HW_SW_STROBE_SEL_BIT, LMH_MITIGATION_EN_MASK,
        MOD_ENABLE, OVERCURRENT, REG_HDRM_PRGM, REG_INT_RT_STS, REG_IRES, REG_LED_STATUS1,
        REG_LED_STATUS2, REG_MITIGATION_SW, REG_MOD_CTRL, REG_SAFETY_TMR, REG_STROBE_CTRL,
        REG_TGR_CURRENT, REG_THERMAL_THRSH1, SAFETY_TMR_DISABLED, SOURCES, THERMAL_THRSH_MIN,
        VPH_DROOP_FAULT_MASK,
    },
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{Paced, delay},
};
use spmi::{Peripheral, Revision, Spmi};
/// Converter timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Settling delay after a software LMH request.
    pub mitigation: Duration,
    /// Optional worker polling budget for ramp completion.
    pub ramp: Bound,
}

impl Timeouts {
    /// linux: qpnp_flash_led_switch_set. Ramp polling is an alternative
    /// to the interrupt, with margin over 128 steps of 25.6 µs.
    pub const LINUX: Self = Self {
        mitigation: us(500),
        ramp: Bound::new(ms(5), us(100)),
    };
}
/// Shared converter settings and populated channels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// SPMI page.
    pub page: Peripheral,
    /// Electrical limits in channel order.
    pub channels: [Option<Channel>; 3],
    /// Converter model.
    pub power: Power,
    /// Initial settings.
    pub profile: Profile,
    /// Control timing.
    pub timeouts: Timeouts,
}

impl Config {
    /// PM6150L with caller-supplied LEDs.
    pub const fn pm6150l(page: Peripheral, channels: [Option<Channel>; 3]) -> Self {
        Self {
            page,
            channels,
            power: Power::LINUX,
            profile: Profile::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No I/O.
    New,
    /// Partial update, recover with stop.
    Changing,
    /// Sources off and converter ready.
    Idle,
    /// Sources armed.
    Active,
    /// Disarmed and released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Idle => Configured,
        Active => Running,
        Stopped => Stopped,
    }
}
/// One converter. Track the settings actually applied to each channel.
pub struct Controller {
    cfg: Config,
    state: State,
    detected: Option<Revision>,
    plan: Plan,
    saved: Option<[u8; 3]>,
    lmh: bool,
}
const SW: u8 = LMH_MITIGATION_EN_MASK | CHGR_MITIGATION_EN_MASK;
impl Controller {
    /// Validate wiring, limits and profile. No I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        cfg.profile.settings(cfg.power, cfg.channels)?;
        Ok(Self {
            cfg,
            state: State::New,
            detected: None,
            plan: Plan::OFF,
            saved: None,
            lmh: false,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Peripheral header read at handoff.
    pub const fn detected(&self) -> Option<Revision> {
        self.detected
    }
    /// Most recently completed channel settings. Read status for timer events.
    pub const fn plan(&self) -> Plan {
        self.plan
    }
    fn configured(&self) -> Result<()> {
        if matches!(self.state, State::Idle | State::Active) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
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
    async fn reg(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized), r: u8) -> Result<u8> {
        self.cfg.page.byte(b, h, r).await.map_err(bus)
    }
    async fn disarm(&mut self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.set(b, h, EN_LED_CTRL, SOURCES, 0).await?;
        self.set(b, h, REG_MITIGATION_SW, SW, 0).await?;
        self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, 0).await?;
        self.lmh = false;
        self.plan = Plan::OFF;
        Ok(())
    }
    /// Disarm inherited triggers, then apply static settings.
    /// linux: qpnp_flash_led_init_settings and qpnp_flash_led_strobe_config.
    pub async fn start(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Revision> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let rev = Revision::read(b, h, self.cfg.page).await.map_err(bus)?;
        if rev.kind != FLASH_TYPE_VAL {
            return Err(Unsupported::Type(rev.kind).into());
        }
        if rev.subtype == FLASH_SUBTYPE_4CH_VAL {
            return Err(Unsupported::Subtype(rev.subtype).into());
        }
        let fields = self
            .cfg
            .profile
            .settings(self.cfg.power, self.cfg.channels)?;
        enter(h, &mut self.state, State::Changing);
        self.detected = Some(rev);
        self.disarm(b, h).await?;
        for (i, ch) in self.cfg.channels.into_iter().enumerate() {
            if let Some(ch) = ch {
                self.set(
                    b,
                    h,
                    REG_HDRM_PRGM + i as u8,
                    0xff,
                    ch.headroom().ok_or(Invalid::Settings)?,
                )
                .await?;
                self.set(b, h, REG_SAFETY_TMR + i as u8, 0xff, SAFETY_TMR_DISABLED)
                    .await?;
            }
        }
        for Field(r, mask, value) in fields {
            if mask != 0 {
                self.set(b, h, r, mask, value).await?;
            }
        }
        enter(h, &mut self.state, State::Idle);
        Ok(rev)
    }
    /// Read status and merge latched parent events with live interrupts.
    pub async fn status(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        latched: u8,
    ) -> Result<Status> {
        let mut status = [0; 3];
        self.cfg
            .page
            .read(b, h, REG_LED_STATUS1, &mut status)
            .await
            .map_err(bus)?;
        Ok(Status::decode(
            status,
            latched | self.reg(b, h, REG_INT_RT_STS).await?,
        ))
    }
    async fn restore(&mut self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if let Some(saved) = self.saved {
            for (i, value) in saved.into_iter().enumerate() {
                self.set(b, h, REG_THERMAL_THRSH1 + i as u8, 7, value)
                    .await?;
            }
            self.saved = None;
        }
        Ok(())
    }
    async fn probe(&self, b: &mut impl Spmi, h: &(impl Sleep + Diag + ?Sized)) -> Result<u8> {
        for i in 0..3 {
            self.set(b, h, REG_THERMAL_THRSH1 + i, 7, THERMAL_THRSH_MIN)
                .await?;
        }
        self.reg(b, h, REG_LED_STATUS2).await
    }
    /// Sample at the lowest three temperature thresholds. Preserve the
    /// original comparators across failures and cancellation. For the
    /// highest active alarm use the lowest current ceiling.
    /// linux: qpnp_flash_led_calc_thermal_current_lim, update_allowed_flash_current.
    async fn thermal(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<u32> {
        let mut saved = [0; 3];
        self.cfg
            .page
            .read(b, h, REG_THERMAL_THRSH1, &mut saved)
            .await
            .map_err(bus)?;
        self.saved = Some(saved);
        let previous = self.state;
        enter(h, &mut self.state, State::Changing);
        let sample = self.probe(b, h).await;
        if sample == Err(Error::Gone) {
            return Err(Error::Gone);
        }
        self.restore(b, h).await?;
        enter(h, &mut self.state, previous);
        let value = sample?;
        if value & (BOB_THM_OVERLOAD | VPH_DROOP_FAULT_MASK | OVERCURRENT) != 0 {
            return Err(Fault::Power(value).into());
        }
        Ok(self.cfg.profile.thermal.limit(value))
    }
    /// Query a total current ceiling for a proposed set of outputs.
    pub async fn available(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        requests: [Option<Request>; 3],
        input: Input,
    ) -> Result<Budget> {
        self.configured()?;
        let plan = Plan::new(self.cfg.channels, requests)?;
        self.budget(b, h, plan, input).await
    }
    async fn budget(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        plan: Plan,
        input: Input,
    ) -> Result<Budget> {
        let mut budget = self.cfg.power.budget(input, plan)?;
        budget.thermal_ua = self.thermal(b, h).await?;
        Ok(budget)
    }
    /// Program pulse current and safety timers while corresponding enables
    /// are low. Commit the new sources together. Keep unchanged channels
    /// running through independent changes.
    /// linux: qpnp_flash_led_switch_set.
    pub async fn apply(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        requests: [Option<Request>; 3],
        input: Input,
    ) -> Result<Plan> {
        self.configured()?;
        let plan = Plan::new(self.cfg.channels, requests)?;
        if plan == Plan::OFF {
            self.off(b, h, SOURCES).await?;
            return Ok(plan);
        }
        let budget = match self.budget(b, h, plan, input).await {
            Err(e @ Error::Device(Fault::Power(_))) => {
                self.off(b, h, SOURCES).await?;
                return Err(e);
            }
            result => result?,
        };
        if plan.total() > budget.available() {
            if self.plan.total() > budget.available() {
                self.off(b, h, SOURCES).await?;
            }
            return Err(Invalid::Budget(budget.available()).into());
        }
        let status = self.status(b, h, 0).await?;
        if status.fault() {
            self.off(b, h, SOURCES).await?;
            if status.supply_fault() {
                return Err(Fault::Power(status.power).into());
            }
            return Err(Fault::Source(status.sources).into());
        }
        self.commit(b, h, plan, budget.mitigate).await?;
        Ok(plan)
    }
    async fn program(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        plan: Plan,
    ) -> Result<()> {
        let mut mask = 0;
        let mut resolution = 0;
        for (i, ch) in plan.channels.into_iter().enumerate() {
            if let Some(ch) = ch
                && self.plan.channels[i] != Some(ch)
            {
                mask |= 3 << (2 * i);
                resolution |= (ch.current.resolution as u8) << (2 * i);
            }
        }
        if mask != 0 {
            self.set(b, h, REG_IRES, mask, resolution).await?;
        }
        for (i, ch) in plan.channels.into_iter().enumerate() {
            if self.plan.channels[i] == ch {
                continue;
            }
            let r = i as u8;
            let (value, timer) = if let Some(ch) = ch {
                self.set(
                    b,
                    h,
                    REG_STROBE_CTRL + r,
                    FLASH_HW_STROBE_MASK,
                    ch.strobe.bits(),
                )
                .await?;
                (ch.current.code, ch.timer)
            } else {
                (0, SAFETY_TMR_DISABLED)
            };
            self.set(b, h, REG_TGR_CURRENT + r, CURRENT_MASK, value)
                .await?;
            self.set(b, h, REG_SAFETY_TMR + r, 0xff, timer).await?;
        }
        // LED2 and LED3 can borrow the first external strobe input.
        if plan.channels[0].is_none()
            && plan.channels[1..]
                .iter()
                .flatten()
                .any(|s| matches!(s.strobe, Strobe::Pin { .. }))
        {
            self.set(
                b,
                h,
                REG_STROBE_CTRL,
                FLASH_HW_STROBE_MASK,
                HW_SW_STROBE_SEL_BIT | 1,
            )
            .await?;
        }
        Ok(())
    }
    async fn commit(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        plan: Plan,
        mitigate: bool,
    ) -> Result<()> {
        let enabled = plan.enabled();
        let was = self.plan.enabled();
        let mut keep = 0;
        for (i, ch) in self.plan.channels.into_iter().enumerate() {
            if ch.is_some() && ch == plan.channels[i] {
                keep |= 1 << i;
            }
        }
        enter(h, &mut self.state, State::Changing);
        if keep != was {
            self.set(b, h, EN_LED_CTRL, SOURCES, keep).await?;
        }
        if enabled == 0 {
            self.set(b, h, REG_MITIGATION_SW, SW, 0).await?;
            self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, 0).await?;
        }
        self.program(b, h, plan).await?;
        let lmh = enabled != 0 && self.cfg.profile.lmh == Mitigation::Software && mitigate;
        if enabled != 0 {
            self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, MOD_ENABLE).await?;
            let charger = self.cfg.profile.charger == Mitigation::Software
                && plan.total() >= u32::from(self.cfg.profile.threshold_ma) * 1000;
            let value = (u8::from(lmh) * LMH_MITIGATION_EN_MASK)
                | (u8::from(charger) * CHGR_MITIGATION_EN_MASK);
            self.set(b, h, REG_MITIGATION_SW, SW, value).await?;
            if lmh && !self.lmh {
                delay(h, self.cfg.timeouts.mitigation).await;
            }
            if keep != enabled {
                self.set(b, h, EN_LED_CTRL, SOURCES, enabled).await?;
            }
        }
        self.plan = plan;
        self.lmh = lmh;
        enter(
            h,
            &mut self.state,
            if enabled == 0 {
                State::Idle
            } else {
                State::Active
            },
        );
        Ok(())
    }
    /// Disarm a nonempty subset of channels. The last one releases the
    /// module and both software mitigation requests.
    pub async fn off(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        mask: u8,
    ) -> Result<()> {
        self.configured()?;
        if mask == 0 || mask & !SOURCES != 0 {
            return Err(Invalid::Channel.into());
        }
        let mut plan = self.plan;
        for (i, ch) in plan.channels.iter_mut().enumerate() {
            if mask & (1 << i) != 0 {
                *ch = None;
            }
        }
        if plan != self.plan {
            self.commit(b, h, plan, self.lmh).await?;
        }
        Ok(())
    }
    /// Worker for LED faults and ramp events. Preserve a report before
    /// shutting down a faulting group. Expired flash pulses disarm individually.
    pub async fn on_irq(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        latched: u8,
    ) -> Result<Status> {
        self.configured()?;
        let status = self.status(b, h, latched).await?;
        if status.fault() || self.plan.total() > self.cfg.profile.thermal.limit(status.power) {
            self.off(b, h, SOURCES).await?;
        } else if status.expired != 0 {
            self.off(b, h, status.expired).await?;
        }
        Ok(status)
    }
    /// Optional bounded wait for ramp-up or ramp-down. An LED fault or
    /// timeout event also returns its sampled status to the caller.
    pub async fn wait_ramp(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        up: bool,
    ) -> Result<Status> {
        self.configured()?;
        let mut wait = Paced::start(h, Wait::Ramp, self.cfg.timeouts.ramp);
        loop {
            let status = self.on_irq(b, h, 0).await?;
            if status.fault() || status.expired != 0 || if up { status.up() } else { status.down() }
            {
                return Ok(wait.ready(status));
            }
            wait.not_yet(status.irq).await?;
        }
    }
    /// Disarm all outputs even after a canceled operation. Restore any
    /// partially changed thermal comparators before releasing the page.
    pub async fn stop(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.detected.is_some() {
            enter(h, &mut self.state, State::Changing);
            self.disarm(b, h).await?;
            self.restore(b, h).await?;
            self.detected = None;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
