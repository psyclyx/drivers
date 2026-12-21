//! Dynamic qualification of battery relaxation and model learning.
//! linux: max77779_fg_dynrelax, maxfg_dynrel_can_relax,
//! maxfg_dynrel_mark_det and maxfg_dynrel_override_dxacc.
use crate::{
    Gauge, Invalid, Result,
    health::{Accumulators, Update},
    wire,
};
use hw::{Diag, Sleep};
use i2c::{Addr, I2c};

/// Controls for one calibrated battery model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Allowed RelaxCFG setting.
    pub allow: u16,
    /// Restricted RelaxCFG. If equal to `allow`, restore old
    /// accumulators after an unqualified detection.
    pub inhibit: u16,
    /// Minimum VFSOC change in units of 1/256 percent. Zero disables
    /// dynamic qualification and restores `allow`.
    pub delta: u16,
    /// Minimum LearnStage before making dynamic changes.
    pub stage: u8,
    /// Inclusive qualifying temperature interval in tenths of a degree.
    pub temperature: Option<(i16, i16)>,
    /// Inclusive voltage interval in which relaxation is inhibited, µV.
    pub exclude: Option<(u32, u32)>,
}
impl Config {
    /// Evaluate the model, excluding inhibit-band endpoints.
    pub fn permits(self, sample: Observation, last: Option<Observation>) -> bool {
        sample.soc <= 100 * 256
            && self
                .temperature
                .is_none_or(|(lo, hi)| (lo..=hi).contains(&sample.temperature))
            && self
                .exclude
                .is_none_or(|(lo, hi)| !(lo..=hi).contains(&sample.ocv_uv))
            && last.is_none_or(|p| sample.soc.abs_diff(p.soc) >= self.delta)
    }
}
/// One qualified measurement and its cumulative learning state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Observation {
    /// Raw VFSOC in units of 1/256 percent.
    pub soc: u16,
    /// Cell temperature in tenths of a degree.
    pub temperature: i16,
    /// Open-circuit voltage in µV.
    pub ocv_uv: u32,
    /// dQAcc and dPAcc.
    pub accumulators: Accumulators,
}
/// Completed change, reported to the host for logging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// No change.
    Unchanged,
    /// Relaxation qualified.
    Allow,
    /// Relaxation blocked, including a sticky repeated detection.
    Inhibit,
    /// A new detection was accepted and further learning blocked.
    Detected(Observation),
    /// Restored both accumulators after an unqualified detection.
    Restored,
}
#[derive(Clone, Copy)]
struct Change {
    update: Update,
    action: Action,
}

/// Worker state for one model, gauge and shadow target. Drop and
/// recreate after a model change, pack replacement or POR.
pub struct Worker {
    cfg: Config,
    shadow: Addr,
    allowed: Option<bool>,
    last: Option<Observation>,
    change: Option<Change>,
}
impl Worker {
    /// Validate calibration intervals before first use.
    pub fn new(cfg: Config, shadow: Addr) -> Result<Self> {
        if cfg.stage > 7
            || cfg.delta > 100 * 256
            || cfg.temperature.is_some_and(|p| p.0 > p.1)
            || cfg.exclude.is_some_and(|p| p.0 > p.1)
        {
            return Err(Invalid::Model.into());
        }
        Ok(Self {
            cfg,
            shadow,
            last: None,
            allowed: None,
            change: None,
        })
    }
    /// Most recent accepted event.
    pub const fn last(&self) -> Option<Observation> {
        self.last
    }
    /// Last confirmed permission. Unavailable before startup and during
    /// interrupted updates.
    pub const fn allowed(&self) -> Option<bool> {
        if self.change.is_some() {
            None
        } else {
            self.allowed
        }
    }
    /// True if the next call must finish an interrupted change.
    pub const fn pending(&self) -> bool {
        self.change.is_some()
    }

    fn gate(&self, allowed: bool) -> Change {
        let (value, action) = if allowed {
            (self.cfg.allow, Action::Allow)
        } else {
            (self.cfg.inhibit, Action::Inhibit)
        };
        Change {
            update: Update::Relax(self.shadow, value),
            action,
        }
    }

    fn decide(&self, stage: u8, detected: bool, obs: Observation) -> Option<Change> {
        if self.allowed.is_none() || self.cfg.delta == 0 {
            let allow = self.cfg.delta == 0 || self.cfg.permits(obs, self.last);
            return (self.allowed != Some(allow)).then(|| self.gate(allow));
        }
        if stage < self.cfg.stage {
            return None;
        }
        if !detected {
            let allow = self.cfg.permits(obs, self.last);
            return (self.allowed != Some(allow)).then(|| self.gate(allow));
        }
        if self.allowed == Some(true) && obs.soc <= 100 * 256 {
            return Some(Change {
                action: Action::Detected(obs),
                ..self.gate(false)
            });
        }
        if self.cfg.allow == self.cfg.inhibit {
            self.last.map(|old| Change {
                update: Update::Accumulate(old.accumulators),
                action: Action::Restored,
            })
        } else {
            Some(self.gate(false))
        }
    }

    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        gauge: &mut Gauge,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Change>> {
        gauge.ready(b, h).await?;
        gauge.valid(b, h).await?;
        let stage = ((gauge.read(b, h, 0x2f).await? >> 4) & 7) as u8;
        let fstat = gauge.read(b, h, 0x3d).await?;
        let sample = Observation {
            soc: gauge.read(b, h, 0x39).await?,
            temperature: wire::temperature(gauge.read(b, h, 0x1b).await?),
            ocv_uv: wire::voltage_uv(gauge.read(b, h, 0x37).await?),
            accumulators: Accumulators {
                dp: gauge.read(b, h, 0x46).await?,
                dq: gauge.read(b, h, 0x45).await?,
            },
        };
        // Discard the observation if detection or readiness changed.
        let after = gauge.read(b, h, 0x3d).await?;
        gauge.valid(b, h).await?;
        if (fstat ^ after) & 0x201 != 0 || after & 1 != 0 {
            return Ok(None);
        }
        Ok(self.decide(stage, fstat & 0x200 != 0, sample))
    }
    /// Call once at startup, on learning events and as temperature or
    /// voltage changes. A cancelled write is replayed on the next call.
    /// After bus loss reestablish the same gauge and call `secure` first.
    pub async fn service<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        gauge: &mut Gauge,
        b: &mut B,
        h: &H,
    ) -> Result<Action> {
        if self.shadow == gauge.c.addr {
            return Err(Invalid::Model.into());
        }
        if self.change.is_none() {
            self.change = self.read(gauge, b, h).await?;
        }
        let Some(change) = self.change else {
            return Ok(Action::Unchanged);
        };
        gauge.tune(b, h, change.update).await?;
        if let Action::Detected(obs) = change.action {
            self.last = Some(obs);
        }
        self.allowed = Some(change.action == Action::Allow);
        self.change = None;
        Ok(change.action)
    }
}
