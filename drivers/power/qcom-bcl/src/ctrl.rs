//! PMIC5 BCL worker. linux: drivers/thermal/qcom/bcl_pmic5.c.
use crate::{
    CurrentTrip, Error, Fault, Input, Invalid, Limits, Measurement, Result, Scale, VoltageTrips,
    error::bus,
    regs::{
        BCL_IBAT_HIGH, BCL_IBAT_READ, BCL_IBAT_TOO_HIGH, BCL_IRQ_STATUS, BCL_MONITOR_EN,
        BCL_VBAT_ADC_LOW, BCL_VBAT_CONV_REQ, BCL_VBAT_NO_READING, BCL_VBAT_READ, MONITOR,
    },
    wire::voltage,
};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::{Peripheral, Spmi};
/// One hardware monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// PMIC peripheral address.
    pub page: Peripheral,
    /// Hardware conversion profile.
    pub scale: Scale,
}

/// Firmware settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Voltage conversion enabled.
    pub voltage: bool,
    /// Monitor originally enabled.
    pub enabled: bool,
    /// Original current comparator bytes.
    pub thresholds: [u8; 2],
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No transfers.
    Attached,
    /// Reading firmware settings.
    Starting,
    /// Samples available.
    Running,
    /// Replacing or recovering settings.
    Updating,
    /// Restoring firmware values.
    Stopping,
    /// Monitor handed back.
    Stopped,
    /// Recover or stop before reusing.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Updating => Configured,
        Stopping => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// A fresh ADC value, the previous valid observation, or no data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reading<T> {
    /// Live conversion.
    Fresh(T),
    /// No new conversion since the last read.
    Cached(T),
    /// No previous reading or converter unavailable.
    Unavailable,
}
impl<T: Copy> Reading<T> {
    /// Value of either a fresh or a cached reading.
    pub const fn value(self) -> Option<T> {
        match self {
            Self::Fresh(v) | Self::Cached(v) => Some(v),
            Self::Unavailable => None,
        }
    }
    pub(crate) fn select(fresh: Option<T>, old: Option<T>) -> Self {
        match fresh {
            Some(v) => Self::Fresh(v),
            None => old.map_or(Self::Unavailable, Self::Cached),
        }
    }
}
/// Live battery status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Active limit bitmap.
    pub levels: u8,
    /// Signed discharge current.
    pub current_ma: Reading<i32>,
    /// Battery voltage.
    pub voltage_mv: Reading<u32>,
}

/// Worker result after parent IRQ acknowledgment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Delivered events still asserted by the peripheral.
    pub pending: u8,
    /// Snapshot taken at service.
    pub sample: Snapshot,
}

/// One independent BCL instance.
pub struct Controller {
    cfg: Config,
    state: State,
    boot: Option<Detected>,
    current: Option<i32>,
    voltage: Option<u32>,
    thresholds: [u8; 2],
}
impl Controller {
    /// Attach a peripheral page.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            boot: None,
            current: None,
            voltage: None,
            thresholds: [0; 2],
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware configuration, retained through failed writes.
    pub const fn detected(&self) -> Option<Detected> {
        self.boot
    }
    /// Last verified comparator bytes.
    pub const fn thresholds(&self) -> [u8; 2] {
        self.thresholds
    }
    fn active(&self) -> Result<Detected> {
        self.boot
            .filter(|_| self.state == State::Running)
            .ok_or(Error::Invalid(Invalid::State))
    }
    async fn pair<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<[u8; 2]> {
        let mut raw = [0; 2];
        self.cfg
            .page
            .read(b, h, BCL_IBAT_HIGH, &mut raw)
            .await
            .map_err(bus)?;
        Ok(raw)
    }
    async fn enable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let page = self.cfg.page;
        page.update(b, h, BCL_MONITOR_EN, MONITOR, if on { MONITOR } else { 0 })
            .await
            .map_err(bus)?;
        let got = page.byte(b, h, BCL_MONITOR_EN).await.map_err(bus)?;
        if (got & MONITOR != 0) != on {
            return Err(Error::Device(Fault::Enable(got)));
        }
        Ok(())
    }
    fn finish<T>(&mut self, h: &(impl Diag + ?Sized), result: Result<T>, next: State) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { next } else { State::Failed },
        );
        result
    }
    async fn discover<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        let page = self.cfg.page;
        Ok(Detected {
            voltage: page.byte(b, h, BCL_VBAT_CONV_REQ).await.map_err(bus)? != 0,
            enabled: page.byte(b, h, BCL_MONITOR_EN).await.map_err(bus)? & MONITOR != 0,
            thresholds: self.pair(b, h).await?,
        })
    }
    /// Discover available ADC channels and turn on monitoring.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        if self.boot.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.discover(b, h).await;
        let boot = match r {
            Ok(d) => d,
            Err(e) => return self.finish(h, Err(e), State::Running),
        };
        self.boot = Some(boot);
        self.thresholds = boot.thresholds;
        self.invalidate();
        let r = self.enable(b, h, true).await;
        self.finish(h, r, State::Running).map(|()| boot)
    }
    /// Read the three firmware voltage thresholds, if the ADC is enabled.
    pub async fn voltage_trips<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<VoltageTrips>> {
        if !self.active()?.voltage {
            return Ok(None);
        }
        let mut raw = [0; 3];
        self.cfg
            .page
            .read(b, h, BCL_VBAT_ADC_LOW, &mut raw)
            .await
            .map_err(bus)?;
        Ok(Some(self.cfg.scale.voltage_trips(raw)))
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        pair: [u8; 2],
    ) -> Result<()> {
        self.cfg
            .page
            .write(b, h, BCL_IBAT_HIGH, &pair)
            .await
            .map_err(bus)?;
        if self.pair(b, h).await? != pair {
            return Err(Error::Device(Fault::Threshold));
        }
        Ok(())
    }
    /// Replace the comparator pair in one SPMI write. The caller owns
    /// parent interrupt masking and can leave unused levels masked.
    pub async fn set_limits<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        limits: Limits,
    ) -> Result<()> {
        let pair = self.cfg.scale.limits(self.active()?.thresholds, limits)?;
        if pair == self.thresholds {
            return Ok(());
        }
        enter(h, &mut self.state, State::Updating);
        let r = self.program(b, h, pair).await;
        self.finish(h, r, State::Running)?;
        self.thresholds = pair;
        Ok(())
    }
    /// Update just one current comparator. Keep its parent IRQ masked.
    /// A failed or cancelled write requires restore before further use.
    pub async fn set_limit<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        which: CurrentTrip,
        ma: Option<u32>,
    ) -> Result<()> {
        let firmware = self.active()?.thresholds;
        let pair = self
            .cfg
            .scale
            .replace(self.thresholds, firmware, which, ma)?;
        if pair == self.thresholds {
            return Ok(());
        }
        let register = match which {
            CurrentTrip::High => BCL_IBAT_HIGH,
            CurrentTrip::Severe => BCL_IBAT_TOO_HIGH,
        };
        enter(h, &mut self.state, State::Updating);
        let result = async {
            self.cfg
                .page
                .write(b, h, register, &[pair[which.index()]])
                .await
                .map_err(bus)?;
            if self.pair(b, h).await? != pair {
                return Err(Fault::Threshold.into());
            }
            Ok(())
        }
        .await;
        self.finish(h, result, State::Running)?;
        self.thresholds = pair;
        Ok(())
    }
    /// Discard cached conversion values after a battery change.
    pub fn invalidate(&mut self) {
        self.current = None;
        self.voltage = None;
    }
    /// Read just the selected hardware input. An alarm needs only the
    /// status byte, even if a current or voltage conversion is unavailable.
    pub async fn measure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        input: Input,
    ) -> Result<Measurement> {
        let detected = self.active()?;
        let page = self.cfg.page;
        match input {
            Input::Alarm(level) => {
                let bits = page.byte(b, h, BCL_IRQ_STATUS).await.map_err(bus)?;
                Ok(Measurement::Alarm(level.status(bits)))
            }
            Input::Current(_) => {
                let raw = page.byte(b, h, BCL_IBAT_READ).await.map_err(bus)?;
                let sample = self.current_sample(raw);
                self.current = sample.value();
                Ok(Measurement::Current(sample))
            }
            Input::Voltage(_) => {
                if !detected.voltage {
                    return Ok(Measurement::Voltage(Reading::Unavailable));
                }
                let raw = page.byte(b, h, BCL_VBAT_READ).await.map_err(bus)?;
                let sample = self.voltage_sample(raw);
                self.voltage = sample.value();
                Ok(Measurement::Voltage(sample))
            }
        }
    }
    fn current_sample(&self, raw: u8) -> Reading<i32> {
        Reading::select(
            (raw != 0).then(|| self.cfg.scale.current(raw)),
            self.current,
        )
    }
    fn voltage_sample(&self, raw: u8) -> Reading<u32> {
        Reading::select(
            (raw != BCL_VBAT_NO_READING).then(|| voltage(raw)),
            self.voltage,
        )
    }
    /// Read status, current and available voltage. Cache only complete samples.
    pub async fn sample<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Snapshot> {
        let voltage_enabled = self.active()?.voltage;
        let page = self.cfg.page;
        let levels = page.byte(b, h, BCL_IRQ_STATUS).await.map_err(bus)? & 7;
        let i = page.byte(b, h, BCL_IBAT_READ).await.map_err(bus)?;
        let current_ma = self.current_sample(i);
        let voltage_mv = if voltage_enabled {
            let v = page.byte(b, h, BCL_VBAT_READ).await.map_err(bus)?;
            self.voltage_sample(v)
        } else {
            Reading::Unavailable
        };
        self.current = current_ma.value();
        self.voltage = voltage_mv.value();
        Ok(Snapshot {
            levels,
            current_ma,
            voltage_mv,
        })
    }
    /// linux: bcl_handle_irq. Honor only still-active delivered levels.
    pub async fn on_irq<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        delivered: u8,
    ) -> Result<Event> {
        if delivered == 0 || delivered & !7 != 0 {
            return Err(Error::Invalid(Invalid::Irq));
        }
        let sample = self.sample(b, h).await?;
        Ok(Event {
            pending: sample.levels & delivered,
            sample,
        })
    }
    /// Reapply the last confirmed pair after recovering the SPMI bus.
    pub async fn restore<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.boot.ok_or(Error::Invalid(Invalid::State))?;
        enter(h, &mut self.state, State::Updating);
        let r = async {
            self.program(b, h, self.thresholds).await?;
            self.enable(b, h, true).await
        }
        .await;
        self.finish(h, r, State::Running)
    }
    /// Return the initial threshold pair and enable state.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let boot = self.boot.ok_or(Error::Invalid(Invalid::State))?;
        let replace = self.state != State::Running || self.thresholds != boot.thresholds;
        enter(h, &mut self.state, State::Stopping);
        let r = async {
            if replace {
                self.program(b, h, boot.thresholds).await?;
            }
            self.enable(b, h, boot.enabled).await
        }
        .await;
        self.finish(h, r, State::Stopped)?;
        self.thresholds = boot.thresholds;
        self.boot = None;
        Ok(())
    }
}
