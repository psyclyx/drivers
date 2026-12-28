//! PMIC temperature alarm and stage hysteresis.
//! linux: thermal/qcom/qcom-spmi-temp-alarm.c.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus, monitor::Thermal, wire};
use hw::{
    Diag, Sleep,
    error::{BusError, Kind},
    irq::Trigger,
    lifecycle::enter,
};
use spmi::{Peripheral, Spmi};
use thermal::{Sensor, Zones};

const STATUS: u8 = 0x08;
const SHUTDOWN_CTRL1: u8 = 0x40;
const ALARM_CTRL: u8 = 0x46;
const OVERRIDE_S2: u8 = 1 << 6;
const RATE_25HZ: u8 = 1 << 3;
const FORCE_ENABLE: u8 = 1 << 7;
const THRESHOLD: u8 = 3;
const HYSTERESIS: i32 = 2_000;
const DEFAULT_TEMP: i32 = 37_000;

/// Temperature acquisition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Estimate temperature from transitions and hysteresis.
    Stages,
    /// Use a calibrated reading with a stage-dependent lower bound.
    Adc,
}

/// Alarm ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    /// Read firmware settings without changing the PMIC.
    Observe,
    /// Program thresholds and keep autonomous stage-two shutdown.
    Hardware,
    /// Use the Linux critical-trip policy with a live thermal worker.
    Supervised,
}

/// Temperature alarm settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// SPMI peripheral.
    pub page: Peripheral,
    /// Acquisition path.
    pub source: Source,
    /// Ownership of alarm enable and trip programming.
    pub control: Control,
    /// Critical trip in millidegrees Celsius, ignored in observation mode.
    pub critical: Option<i32>,
}

/// Identified alarm generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Revision {
    /// Gen2 state encoding.
    pub gen2: bool,
    /// Major in the high byte and minor in the low byte.
    pub digital: u16,
}

impl Revision {
    /// Edge routing for the parent PMIC peripheral interrupt.
    #[must_use]
    pub const fn trigger(self) -> Trigger {
        if self.gen2 {
            Trigger::Both
        } else {
            Trigger::Rising
        }
    }
    /// Gen2 revision 1.0 and later have a different threshold table.
    #[must_use]
    pub const fn revised(self) -> bool {
        self.gen2 && self.digital >= 0x100
    }
    /// Compose only the threshold, rate and S2 ownership bits.
    /// linux: qpnp_tm_update_critical_trip_temp(). A trip between
    /// hardware steps selects the next higher step. Some Gen2 revisions
    /// must retain autonomous shutdown even with host supervision.
    #[must_use]
    pub fn setting(self, source: Source, control: Control, critical: Option<i32>) -> Option<u8> {
        if control == Control::Observe {
            return None;
        }
        let minimum = wire::thresholds(self.revised(), 0)[1].cast_signed();
        let maximum = minimum + 15_000;
        let Some(t) = critical.filter(|t| *t >= minimum) else {
            return Some(RATE_25HZ);
        };
        let code = 3 - ((maximum - t.min(maximum)).cast_unsigned() / 5_000) as u8;
        let autonomous = self.gen2 && matches!(self.digital, 1 | 2 | 0x0100 | 0x0101);
        let supervised = control == Control::Supervised
            && !autonomous
            && (t <= maximum || source == Source::Adc);
        Some(RATE_25HZ | code | if supervised { OVERRIDE_S2 } else { 0 })
    }
    pub(crate) async fn probe<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Self> {
        let mut id = [0; 6];
        page.read(b, h, 0, &mut id).await.map_err(bus)?;
        Self::from_id(id).ok_or(Unsupported::Page(id[5]).into())
    }
    /// Gen2 v2 has another threshold layout, see [`crate::stages`].
    pub(crate) const fn from_id(id: [u8; 6]) -> Option<Self> {
        if id[4] != 9 || !matches!(id[5], 8 | 9) || (id[5] == 9 && id[1] >= 2) {
            return None;
        }
        Some(Self {
            gen2: id[5] == 9,
            digital: u16::from_le_bytes([id[0], id[1]]),
        })
    }
    pub(crate) async fn settings<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Thermal> {
        let ctrl = page.byte(b, h, SHUTDOWN_CTRL1).await.map_err(bus)?;
        let status = page.byte(b, h, STATUS).await.map_err(bus)?;
        Ok(Thermal {
            stage: wire::stage(self.gen2, status),
            trips: wire::thresholds(self.revised(), ctrl),
        })
    }
}

/// Last successful reading, with its hardware context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Alarm stage.
    pub stage: u8,
    /// Millidegrees Celsius.
    pub temperature: i32,
}

impl Sample {
    /// Initial temperature without an ADC.
    #[must_use]
    pub fn initial(revised: bool, ctrl: u8, stage: u8) -> Option<Self> {
        match stage {
            0 => Some(Self {
                stage,
                temperature: DEFAULT_TEMP,
            }),
            1..=3 => Some(Self {
                stage,
                temperature: wire::thresholds(revised, ctrl)[usize::from(stage - 1)].cast_signed(),
            }),
            _ => None,
        }
    }
    /// linux: qpnp_tm_update_temp_no_adc(). A falling edge uses the
    /// threshold of the stage just above the new one.
    #[must_use]
    pub fn transition(self, revised: bool, ctrl: u8, stage: u8) -> Option<Self> {
        if self.stage > 3 || stage > 3 {
            return None;
        }
        let trips = wire::thresholds(revised, ctrl);
        let temperature = match stage.cmp(&self.stage) {
            core::cmp::Ordering::Greater => {
                trips[usize::from(stage - 1)].cast_signed() + HYSTERESIS
            }
            core::cmp::Ordering::Less => trips[usize::from(stage)].cast_signed() - HYSTERESIS,
            core::cmp::Ordering::Equal => self.temperature,
        };
        Some(Self { stage, temperature })
    }
    /// linux: qpnp_tm_get_temp(). Stage zero has no lower bound.
    #[must_use]
    pub fn measured(revised: bool, ctrl: u8, stage: u8, temperature: i32) -> Option<Self> {
        let min = Self::initial(revised, ctrl, stage)?;
        let temperature = if stage == 0 {
            temperature
        } else {
            temperature.max(min.temperature)
        };
        Some(Self { stage, temperature })
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register access.
    Attached,
    /// Inspecting firmware settings or updating the threshold.
    Starting,
    /// Ready to accept a temperature request.
    Running,
    /// Waiting for status or a fresh ADC result.
    Sampling,
    /// Returning autonomous stage-two shutdown to hardware.
    Stopping,
    /// Interrupted request or transport fault.
    Failed,
    /// Worker has released the page.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Sampling => Running,
        Stopping => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}

/// Thermal alarm for one PMIC page. Lend the ADC for one sample at a
/// time. When supervision is selected the host must keep its shutdown
/// worker running until a successful stop.
pub struct TempAlarm {
    cfg: Config,
    state: State,
    revision: Option<Revision>,
    ctrl: u8,
    last: Option<Sample>,
    rearm: bool,
}

async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    reg: u8,
    mask: u8,
    val: u8,
) -> Result<()> {
    if !page
        .update_checked(b, h, reg, mask, val)
        .await
        .map_err(bus)?
    {
        return Err(Fault::Control(reg).into());
    }
    Ok(())
}

impl TempAlarm {
    /// Bind a page without accessing the device.
    #[must_use]
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            revision: None,
            ctrl: 0,
            last: None,
            rearm: false,
        }
    }
    /// Lifecycle including cancelled requests.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last successfully identified revision.
    #[must_use]
    pub const fn revision(&self) -> Option<Revision> {
        self.revision
    }
    /// True when stop must return autonomous S2 control to the PMIC.
    #[must_use]
    pub const fn needs_rearm(&self) -> bool {
        self.rearm
    }
    /// Last complete sample in the current run.
    #[must_use]
    pub fn sample_cached(&self) -> Option<Sample> {
        if self.state == State::Running {
            self.last
        } else {
            None
        }
    }

    /// Inspect or configure the alarm after boot or resume, before
    /// unmasking the parent interrupt. The first ADC result is obtained
    /// by [`Self::sample_adc`].
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.apply(b, h, self.cfg.critical).await
    }
    /// Reprogram a running alarm, invalidating the old estimate. On
    /// cancellation, recover the bus, stop and start again.
    pub async fn set_critical<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        critical: Option<i32>,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.cfg.control == Control::Observe {
            return Err(Unsupported::ReadOnly.into());
        }
        self.apply(b, h, critical).await
    }
    async fn apply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        critical: Option<i32>,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        self.last = None;
        let r = self.configure(b, h, critical).await;
        if r.is_ok() {
            self.cfg.critical = critical;
        }
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        critical: Option<i32>,
    ) -> Result<()> {
        let cfg = self.cfg;
        let rev = Revision::probe(b, h, cfg.page).await?;
        if self.revision.is_some_and(|old| old != rev) {
            return Err(Unsupported::Page(if rev.gen2 { 9 } else { 8 }).into());
        }
        self.revision = Some(rev);
        if let Some(bits) = rev.setting(cfg.source, cfg.control, critical) {
            // Verify the alarm is enabled before any handoff to software.
            update(b, h, cfg.page, ALARM_CTRL, FORCE_ENABLE, FORCE_ENABLE).await?;
            self.rearm = true;
            update(
                b,
                h,
                cfg.page,
                SHUTDOWN_CTRL1,
                THRESHOLD | OVERRIDE_S2 | RATE_25HZ,
                bits,
            )
            .await?;
            self.rearm = bits & OVERRIDE_S2 != 0;
            self.ctrl = bits;
        } else {
            self.ctrl = cfg.page.byte(b, h, SHUTDOWN_CTRL1).await.map_err(bus)?;
        }
        let stage = self.stage(b, h, rev).await?;
        if cfg.source == Source::Stages {
            self.last = Sample::initial(rev.revised(), self.ctrl, stage);
        }
        Ok(())
    }
    async fn stage<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        rev: Revision,
    ) -> Result<u8> {
        Ok(wire::stage(
            rev.gen2,
            self.cfg.page.byte(b, h, STATUS).await.map_err(bus)?,
        ))
    }

    fn begin<H: Diag + ?Sized>(&mut self, h: &H, source: Source) -> Result<Revision> {
        if self.state != State::Running || self.cfg.source != source {
            return Err(Invalid::State.into());
        }
        let rev = self.revision.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Sampling);
        Ok(rev)
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, result: Result<Sample>) -> Result<Sample> {
        self.last = result.as_ref().ok().copied();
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
    /// Handle an alarm edge or poll on a system without an ADC.
    pub async fn sample<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let rev = self.begin(h, Source::Stages)?;
        let result = self.stage(b, h, rev).await.and_then(|stage| {
            self.last
                .and_then(|prev| prev.transition(rev.revised(), self.ctrl, stage))
                .ok_or(Invalid::State.into())
        });
        self.finish(h, result)
    }
    /// Read the stage before the ADC, serializing both over the same
    /// bus. On failure recover the provider before stopping the alarm.
    pub async fn sample_adc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, A: Sensor<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
    ) -> Result<Sample> {
        let rev = self.begin(h, Source::Adc)?;
        let result = match self.stage(b, h, rev).await {
            Err(e) => Err(e),
            Ok(stage) => match adc.temperature(b, h).await {
                Ok(t) => Sample::measured(rev.revised(), self.ctrl, stage, t)
                    .ok_or(Invalid::State.into()),
                Err(e) => Err(match e.bus_kind() {
                    Kind::Gone => Error::Gone,
                    k => Fault::Sensor(k).into(),
                }),
            },
        };
        self.finish(h, result)
    }
    /// Mask the interrupt first. Leave the comparator running and
    /// return S2 shutdown to hardware if it could be host-managed.
    /// On failure retain the worker and retry after bus recovery.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.last = None;
        if self.rearm {
            if let Err(e) = update(b, h, self.cfg.page, SHUTDOWN_CTRL1, OVERRIDE_S2, 0).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            self.rearm = false;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl Zones for TempAlarm {
    type Id = ();
    #[inline]
    fn cached_temperature(&self, (): ()) -> Option<i32> {
        self.sample_cached().map(|s| s.temperature)
    }
}
