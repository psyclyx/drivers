//! Probe, voltage and enable operations. Linux `slg51002_i2c_probe`,
//! `slg51002_regulator_register`, `slg51002_get_status` and regmap ops.

use crate::{
    Error, Events, Fault, FaultLog, Invalid, LinearRange, Mode, Patch, Rail, Result, Revision,
    Selection, Status, Unsupported, Wait,
    regs::{BYPASS, ILIM, SYSCTL_FAULT_LOG1, SYSCTL_MATRIX_CONF_A, SYSCTL_PATN_ID_B0, VOUT_OK},
};
use core::time::Duration;
use hw::{Bound, Diag, Instant, Sleep, lifecycle::enter, time::ms, wait::Paced};
use i2c::{Addr, Client, I2c};

/// External power and suspend timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Delay after each upstream supply enable.
    pub supply: Duration,
    /// Delay from CS assertion to first access and from release to reset.
    pub select: Duration,
    /// Delay for PU and for upstream converter shutdown.
    pub settle: Duration,
    /// Inactivity interval before scheduling a power check.
    pub idle: Duration,
}
impl Timeouts {
    /// Minimum intervals in slg51002-core.c.
    pub const LINUX: Self = Self {
        supply: ms(2),
        select: ms(10),
        settle: ms(1),
        idle: ms(500),
    };
}

/// Configuration independent of the power wiring.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Target address.
    pub address: Addr,
    /// Resource matrix interpretation.
    pub mode: Mode,
    /// Optional exact 24-bit pattern ID.
    pub expected_id: Option<u32>,
    /// Power and idle timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// Accept the detected revision and use the standard delays.
    #[must_use]
    pub const fn new(address: Addr, mode: Mode) -> Self {
        Self {
            address,
            mode,
            expected_id: None,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Probe results. Voltage ranges always refer to the particular PMIC
/// instance and reflect its own programmed limits.
#[derive(Debug, Clone, Copy)]
pub struct Detected {
    /// Product pattern.
    pub revision: Revision,
    /// Reset or shutdown history from probe.
    pub history: FaultLog,
    /// Bypassed rails in matrix bit order.
    pub bypass: u8,
    ranges: [Option<LinearRange>; 8],
}
impl Detected {
    /// Available voltage codes for an independently programmable rail.
    #[must_use]
    pub const fn range(&self, rail: Rail) -> Option<LinearRange> {
        if self.bypass & rail.bit() != 0 {
            None
        } else {
            self.ranges[rail as usize]
        }
    }
}

/// Power and access lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Software only.
    Attached,
    /// Power-up, identification or tuning in progress.
    Starting,
    /// Normal register access.
    Ready,
    /// A modification may have partially reached hardware.
    Programming,
    /// Idle outputs confirmed. Optional supplies are being released.
    Suspending,
    /// Idle with CS held high.
    Suspended,
    /// No bus accesses until restart.
    Stopped,
    /// Restart required.
    Failed,
    /// Host adapter disappeared.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Starting=>Handoff,Ready=>Running,Programming=>Configured,
        Suspending=>Configured,Suspended=>Stopped,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// Shared PMIC owner.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) client: Client,
    pub(crate) state: State,
    pub(crate) last: Instant,
    detected: Option<Detected>,
    pub(crate) pending: Events,
    pub(crate) power: crate::power::Power,
}
impl Controller {
    /// Validate the address without bus or GPIO access.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        Ok(Self {
            cfg,
            client: Client::new(cfg.address),
            state: State::Attached,
            last: Instant::ZERO,
            detected: None,
            pending: Events::default(),
            power: crate::power::Power::default(),
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Detected geometry from the last successful start.
    #[must_use]
    pub const fn detected(&self) -> Option<&Detected> {
        self.detected.as_ref()
    }
    /// Selected matrix interpretation.
    #[must_use]
    pub const fn mode(&self) -> Mode {
        self.cfg.mode
    }

    pub(crate) fn ready(&self) -> Result<&Detected> {
        match (self.state, &self.detected) {
            (State::Ready, Some(d)) => Ok(d),
            (State::Gone, _) => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn begin<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.state, State::Starting);
        Ok(())
    }
    pub(crate) async fn identify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        init: &[Patch],
    ) -> Result<Revision> {
        let revision = Revision::decode(self.read(b, h, SYSCTL_PATN_ID_B0).await?);
        if self.cfg.expected_id.is_some_and(|v| revision.id() != v) {
            return self.observe(h, Err(Unsupported::Identity(revision.id()).into()));
        }
        self.normalize(b, h).await?;
        let aa = revision == Revision::Aa;
        if aa || !init.is_empty() {
            self.program(b, h, init, true, aa).await?;
        }
        Ok(revision)
    }

    pub(crate) async fn discover<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        revision: Revision,
    ) -> Result<()> {
        let history = FaultLog(self.byte(b, h, SYSCTL_FAULT_LOG1).await?);
        let mut d = Detected {
            revision,
            history,
            bypass: 0,
            ranges: [None; 8],
        };
        if self.cfg.mode.has_ldos() {
            for rail in Rail::ALL {
                let r = rail.regs();
                let [low, high] = self.read(b, h, r.minv).await?;
                let Some(range) = rail.range(low, high) else {
                    return self.observe(h, Err(Fault::Limits(rail.number()).into()));
                };
                d.ranges[rail as usize] = Some(range);
                if rail.can_bypass() && self.byte(b, h, r.trim2).await? & BYPASS != 0 {
                    d.bypass |= rail.bit();
                }
            }
        }
        self.detected = Some(d);
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    /// Identify and initialize an externally powered chip with no overrides.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.start_with(b, h, &[]).await
    }

    /// Apply revision tuning followed by volatile initialization fields.
    /// Repeat the same overrides on each restart after power loss.
    pub async fn start_with<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        init: &[Patch],
    ) -> Result<()> {
        self.begin(h)?;
        self.power.external(h, self.cfg.timeouts.select).await;
        let revision = self.identify(b, h, init).await?;
        self.discover(b, h, revision).await
    }

    pub(crate) fn ldo(&self) -> Result<&Detected> {
        let d = self.ready()?;
        if !self.cfg.mode.has_ldos() {
            return Err(Unsupported::Mode.into());
        }
        Ok(d)
    }
    pub(crate) fn limits(&self, rail: Rail) -> Result<LinearRange> {
        self.ldo()?
            .range(rail)
            .ok_or_else(|| Unsupported::Bypass(rail.number()).into())
    }

    /// Change one voltage selector after checking both requested limits
    /// against the device's MINV and MAXV. The output may already be on.
    pub async fn set_voltage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        min_uv: u32,
        max_uv: u32,
    ) -> Result<Selection> {
        let range = self.limits(rail)?;
        if self.cfg.mode == Mode::Control {
            return Err(Unsupported::Mode.into());
        }
        let selection = range.map(min_uv, max_uv).ok_or(Invalid::Voltage {
            rail: rail.number(),
            min_uv,
            max_uv,
        })?;
        self.update(
            b,
            h,
            &[Patch::new(rail.regs().vsel, 0xff, selection.selector as u8)],
            false,
        )
        .await?;
        Ok(selection)
    }

    /// Read either the effective hardware selector or the requested one.
    pub async fn voltage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        actual: bool,
    ) -> Result<Selection> {
        let range = self.limits(rail)?;
        let r = rail.regs();
        let code = self
            .byte(b, h, if actual { r.actual } else { r.vsel })
            .await?;
        let selector = u16::from(code);
        let uv = range.list(selector).ok_or(Fault::Selector {
            rail: rail.number(),
            selector: code,
        })?;
        Ok(Selection { selector, uv })
    }

    /// Change the matrix enable for exactly one LDO. Poll for VOUT_OK
    /// separately with [`Self::wait_ready`] when a load depends on it.
    pub async fn set_enabled<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        enabled: bool,
    ) -> Result<()> {
        self.ldo()?;
        let bit = rail.bit();
        self.update(
            b,
            h,
            &[Patch::new(
                SYSCTL_MATRIX_CONF_A,
                bit,
                if enabled { bit } else { 0 },
            )],
            false,
        )
        .await
    }

    /// Current enable mask in LDO mode.
    pub async fn enabled<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.ldo()?;
        self.byte(b, h, SYSCTL_MATRIX_CONF_A).await
    }

    /// Distinguish disabled, in regulation, bypassed and faulted outputs.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
    ) -> Result<Status> {
        let mask = self.enabled(b, h).await?;
        if mask & rail.bit() == 0 {
            return Ok(Status::Off);
        }
        let raw = self.byte(b, h, rail.regs().status).await?;
        Ok(rail.status(mask, self.ready()?.bypass, raw))
    }

    /// Wait for an already enabled regulator using the caller's
    /// watchdog. A current limit is reported immediately.
    pub async fn wait_ready<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        bound: Bound,
    ) -> Result<Status> {
        let mask = self.enabled(b, h).await?;
        if mask & rail.bit() == 0 {
            return Err(Invalid::State.into());
        }
        let bypass = self.ready()?.bypass;
        let mut poll = Paced::start(h, Wait::Voltage(rail.number()), bound);
        loop {
            let raw = self.byte(b, h, rail.regs().status).await?;
            if raw & ILIM != 0 {
                return Err(Fault::Current(rail.number()).into());
            }
            if raw & VOUT_OK != 0 {
                return Ok(poll.ready(rail.status(mask, bypass, raw)));
            }
            poll.not_yet(raw).await?;
        }
    }
}
