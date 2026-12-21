//! LED gate and optional boost request.
//! linux: drivers/leds/leds-qti-tri-led.c.
use crate::{
    Fault, Invalid, Mode, Result, Setting, Unsupported,
    error::{bus, pwm},
    regs::{
        PBS_ARG, PBS_DISABLE, PBS_ENABLE, PBS_TRIG_CLR, PBS_TRIG_SET, TRILED_EN_CTL_MASK,
        TRILED_REG_EN_CTL, TRILED_SUBTYPE_LED2H0L12, TRILED_TYPE,
    },
    wire,
};
use hw::{Diag, Sleep, lifecycle::enter};
use pwm::{Pwm, Signal};
use spmi::{Peripheral, Revision, Spmi};
/// Mapping from one LED sink to a PWM output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// PWM provider index.
    pub channel: u8,
    /// Carrier period for brightness and breathing.
    pub period_ns: u64,
}

impl Source {
    /// Default carrier from PWM_PERIOD_DEFAULT_NS.
    pub const fn new(channel: u8) -> Self {
        Self {
            channel,
            period_ns: 1_000_000,
        }
    }
}
/// Populated sources in sink order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// TRI-LED page.
    pub page: Peripheral,
    /// PWM routing.
    pub sources: [Option<Source>; 3],
    /// Optional PBS SDAM page for LED2H0L12.
    pub pbs: Option<Peripheral>,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No peripheral access.
    New,
    /// Incomplete or interrupted update.
    Changing,
    /// Owned sinks off.
    Idle,
    /// One or more owned sinks enabled.
    Active,
    /// Sinks and PWMs released.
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
/// LED state and wiring. The caller supplies the PWM provider on demand.
pub struct Controller {
    cfg: Config,
    owned: u8,
    held: bool,
    state: State,
    detected: Option<Revision>,
    outputs: [Setting; 3],
}
impl Controller {
    /// Validate channel routing and reject page aliases. No I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        let mut owned = 0u8;
        for (i, s) in cfg.sources.into_iter().enumerate() {
            if let Some(src) = s {
                if src.period_ns == 0
                    || cfg.sources[..i]
                        .iter()
                        .flatten()
                        .any(|other| other.channel == src.channel)
                {
                    return Err(Invalid::Config.into());
                }
                owned |= 1 << i;
            }
        }
        if owned == 0 || cfg.pbs == Some(cfg.page) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            cfg,
            held: false,
            owned: wire::mask(owned),
            state: State::New,
            detected: None,
            outputs: [Setting::Off; 3],
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Hardware revision after handoff.
    pub const fn detected(&self) -> Option<Revision> {
        self.detected
    }
    /// Last completed settings, one entry per physical sink.
    pub const fn outputs(&self) -> [Setting; 3] {
        self.outputs
    }
    async fn gate(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        enables: u8,
    ) -> Result<()> {
        if !self
            .cfg
            .page
            .update_checked(b, h, TRILED_REG_EN_CTL, self.owned, enables)
            .await
            .map_err(bus)?
        {
            return Err(Fault::Readback.into());
        }
        Ok(())
    }
    /// linux: __tri_led_set, BOB_CONFIG_EXT_CTRL2_FORCE_EN.
    async fn boost(
        &self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        if let Some(pbs) = self.cfg.pbs {
            let value = if enable { PBS_ENABLE } else { PBS_DISABLE };
            for (r, v) in [(PBS_ARG, value), (PBS_TRIG_CLR, 1), (PBS_TRIG_SET, 1)] {
                pbs.write(b, h, r, &[v]).await.map_err(bus)?;
            }
        }
        Ok(())
    }
    /// Take ownership of the configured sink bits. The caller must start
    /// the PWM provider before driving these outputs.
    /// linux: qpnp_tri_led_hw_init.
    pub async fn start(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Revision> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let rev = Revision::read(b, h, self.cfg.page).await.map_err(bus)?;
        if rev.kind != TRILED_TYPE {
            return Err(Unsupported::Type(rev.kind).into());
        }
        if self.cfg.pbs.is_some() && rev.subtype != TRILED_SUBTYPE_LED2H0L12 {
            return Err(Unsupported::Pbs.into());
        }
        let active = self
            .cfg
            .page
            .byte(b, h, TRILED_REG_EN_CTL)
            .await
            .map_err(bus)?;
        self.detected = Some(rev);
        self.held = active & self.owned != 0;
        enter(h, &mut self.state, State::Changing);
        self.gate(b, h, 0).await?;
        if active & self.owned != 0 && active & TRILED_EN_CTL_MASK & !self.owned == 0 {
            self.boost(b, h, false).await?;
        }
        self.held = false;
        enter(h, &mut self.state, State::Idle);
        Ok(rev)
    }
    /// Set a single source.
    pub async fn set<B: Spmi>(
        &mut self,
        b: &mut B,
        provider: &mut impl Pwm<B>,
        h: &(impl Sleep + Diag + ?Sized),
        source: u8,
        mode: Mode<'_>,
    ) -> Result<()> {
        let mut changes = [None; 3];
        *changes
            .get_mut(usize::from(source))
            .ok_or(Invalid::Source(source))? = Some(mode);
        self.apply(b, provider, h, changes).await
    }
    /// Program all requested PWMs, then commit the sink enables together.
    /// Unchanged sinks keep their brightness and waveform.
    /// linux: __tri_led_config_pwm, __tri_led_set.
    pub async fn apply<B: Spmi>(
        &mut self,
        b: &mut B,
        provider: &mut impl Pwm<B>,
        h: &(impl Sleep + Diag + ?Sized),
        changes: [Option<Mode<'_>>; 3],
    ) -> Result<()> {
        if !matches!(self.state, State::Idle | State::Active) {
            return Err(Invalid::State.into());
        }
        let mut settings = self.outputs;
        let mut signals = [None; 3];
        let mut release = 0;
        for (i, change) in changes.into_iter().enumerate() {
            let Some(mode) = change else {
                continue;
            };
            let source = self.cfg.sources[i].ok_or(Invalid::Source(i as u8))?;
            let (setting, signal) = wire::prepare(source.period_ns, self.outputs[i], mode)?;
            if self.outputs[i] != setting || setting == Setting::Breath {
                if self.outputs[i] == Setting::Breath {
                    release |= 1 << i;
                }
                settings[i] = setting;
                signals[i] = Some((source.channel, signal));
            }
        }
        if signals.iter().all(Option::is_none) {
            return Ok(());
        }
        let old = self
            .cfg
            .page
            .byte(b, h, TRILED_REG_EN_CTL)
            .await
            .map_err(bus)?
            & TRILED_EN_CTL_MASK;
        let mut active = 0;
        for (i, setting) in settings.iter().enumerate() {
            if *setting != Setting::Off {
                active |= 1 << i;
            }
        }
        let next = wire::mask(active) | (old & !self.owned);
        enter(h, &mut self.state, State::Changing);
        // Release all affected patterns before reusing their LUT region.
        if release != 0 {
            self.gate(b, h, old & !wire::mask(release)).await?;
            for (i, source) in self.cfg.sources.iter().enumerate() {
                if release & (1 << i) != 0 {
                    let channel = source.ok_or(Invalid::Source(i as u8))?.channel;
                    provider
                        .apply(b, h, channel, Signal::Off)
                        .await
                        .map_err(pwm)?;
                }
            }
        }
        for (channel, signal) in signals.into_iter().flatten() {
            provider.apply(b, h, channel, signal).await.map_err(pwm)?;
        }
        if active != 0 {
            self.held = true;
        }
        if old == 0 && next != 0 {
            self.boost(b, h, true).await?;
        }
        self.gate(b, h, next).await?;
        if old != 0 && next == 0 {
            self.boost(b, h, false).await?;
        }
        self.held = active != 0;
        self.outputs = settings;
        enter(
            h,
            &mut self.state,
            if active == 0 {
                State::Idle
            } else {
                State::Active
            },
        );
        Ok(())
    }
    /// Gate the owned LEDs independently of the PWM provider. Remain in
    /// Changing so the provider can be recovered before a retry of stop.
    pub async fn quiesce(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.detected.is_none() {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        self.gate(b, h, 0).await?;
        if self.held {
            let remaining = self
                .cfg
                .page
                .byte(b, h, TRILED_REG_EN_CTL)
                .await
                .map_err(bus)?
                & TRILED_EN_CTL_MASK;
            if remaining == 0 {
                self.boost(b, h, false).await?;
            }
            self.held = false;
        }
        self.outputs = [Setting::Off; 3];
        Ok(())
    }
    /// Disconnect all owned sinks, release the provider outputs and stop.
    pub async fn stop<B: Spmi>(
        &mut self,
        b: &mut B,
        provider: &mut impl Pwm<B>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.detected.is_some() {
            self.quiesce(b, h).await?;
            for src in self.cfg.sources.into_iter().flatten() {
                provider
                    .apply(b, h, src.channel, Signal::Off)
                    .await
                    .map_err(pwm)?;
            }
            self.detected = None;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
