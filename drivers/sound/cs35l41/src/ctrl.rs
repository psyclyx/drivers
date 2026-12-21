//! Amplifier lifecycle and ASP signal path.
use crate::{
    Boost, Error, Fault, Invalid, Level, Output, Result, Sharing, Stream, Wait, irq, otp, power,
    regs::{
        AMP_DIG_VOL_CTRL, AMP_GAIN_CTRL, AMP_OUT_MUTE, ASP_TX1_SRC, BSTCVRT_PEAK_CUR, DAC_PCM1_SRC,
        DSP_VIRT1_MBOX_8, DSP1_RX1_SRC, GLOBAL_CLK_CTRL, GPIO_PAD_CONTROL, IRQ1_MASK1,
        IRQ1_RAW_STATUS3, IRQ1_STATUS1, PLL_CLK_CTRL, PWR_CTRL1, PWR_CTRL2, PWR_CTRL3, SP_ENABLES,
        SP_FORMAT, SP_FRAME_RX_SLOT, SP_FRAME_TX_SLOT, SP_RATE_CTRL, SP_RX_WL, SP_TX_WL,
        TST_FS_MON0,
    },
    wire::Fields,
};
use cirrus_dsp::{Algorithm, Register, Transport};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Reset and post-release delay complete.
    Reset,
    /// Reset, boot, patch, calibration, IRQ release or configuration in progress.
    Starting,
    /// Chip initialized and muted.
    Ready,
    /// ASP programmed and muted.
    Configured,
    /// Audio or monitoring active.
    Running,
    /// Hibernate with DSP context retained.
    Sleeping,
    /// ASP, DSP and output stage disabled.
    Stopped,
    /// Reset before restarting.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Starting => Handoff,
        Ready => Configured,
        Configured => Configured,
        Running => Running,
        Sleeping => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Supported silicon revisions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Revision {
    /// A0 errata set.
    A0 = 0xa0,
    /// B0 errata set.
    B0 = 0xb0,
    /// B2 with hibernate capability.
    B2 = 0xb2,
}

/// Identity established during OTP startup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Full DEVID.
    pub id: u32,
    /// Metal revision.
    pub revision: Revision,
    /// Factory calibration layout.
    pub otp: otp::Map,
}

/// Fixed delays and bounded register waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum reset hold.
    pub reset: Duration,
    /// Wait after releasing hardware reset.
    pub release: Duration,
    /// OTP boot completion.
    pub otp: Bound,
    /// Power-up settling.
    pub power_up: Duration,
    /// Power-down status.
    pub power_down: Bound,
    /// CSPL acknowledgement.
    pub mailbox: Bound,
    /// Firmware event and CSPL parameter waits.
    pub update: crate::update::Timing,
    /// Pending power manager writes.
    pub power_manager: Bound,
    /// Initial hibernate wake attempt.
    pub wake: Bound,
    /// Subsequent hibernate wake attempts.
    pub wake_retry: Bound,
    /// PLL lock after starting clocks.
    pub lock: Bound,
}

impl Timeouts {
    /// linux: cs35l41_probe, cs35l41_main_amp_event, cs35l41_set_cspl_mbox_cmd,
    /// cs35l41_exit_hibernate. PLL lock uses the power transition budget.
    pub const LINUX: Self = Self {
        reset: ms(2),
        release: ms(2),
        otp: Bound::new(ms(100), ms(1)),
        power_up: ms(1),
        power_down: Bound::new(ms(100), ms(1)),
        mailbox: Bound::new(ms(5), ms(1)),
        update: crate::update::Timing::LINUX,
        power_manager: Bound::new(ms(1), us(100)),
        wake: Bound::new(ms(2), us(100)),
        wake_retry: Bound::new(ms(1), us(100)),
        lock: Bound::new(ms(100), ms(1)),
    };
}
/// Recovery policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Total attempts to exit hibernation.
    pub wake: u8,
}

impl Retries {
    /// linux: cs35l41_exit_hibernate.
    pub const LINUX: Self = Self { wake: 5 };
}
/// Optional on-chip GPIO pad setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pad {
    /// Pad source selector.
    pub function: u8,
    /// Drive output.
    pub output: bool,
    /// Invert polarity.
    pub inverted: bool,
}

/// Noise gate threshold and delay codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    /// Three-bit threshold.
    pub threshold: u8,
    /// Hardware or DSP delay selector.
    pub delay: u8,
}

/// Class H tracking fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClassH {
    /// Memory depth.
    pub depth: u8,
    /// Headroom control.
    pub headroom: u8,
    /// Release rate.
    pub release: u8,
    /// Weak FET delay.
    pub weak_delay: u8,
    /// Weak FET threshold.
    pub weak_threshold: u8,
    /// Limit the boost voltage.
    pub limit: bool,
}

/// Optional chip settings. Unspecified analogue fields retain their
/// factory values. Supply the actual platform choices where needed.
#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    /// GPIO1 and GPIO2 pad functions.
    pub pads: [Option<Pad>; 2],
    /// SDOUT high impedance mode. Bit zero releases unused slots and
    /// bit one releases the line when all transmit lanes are disabled.
    /// Use mode 3 when sharing SDOUT with another transmitter.
    pub hiz: Option<u8>,
    /// Optional temperature warning threshold selector.
    pub warn: Option<u8>,
    /// Enable zero-crossing gain changes.
    pub zero_cross: bool,
    /// Invert PCM samples.
    pub inverted: bool,
    /// Digital ramp selector.
    pub soft_ramp: u8,
    /// Enable dynamic range enhancement.
    pub dre: bool,
    /// Hardware noise gate channel mask.
    pub gate_mask: Option<u8>,
    /// Hardware noise gate timing.
    pub gate: Option<Gate>,
    /// DSP mixer noise gate timing for both channels.
    pub dsp_gate: Option<Gate>,
    /// Class H tracking settings.
    pub class_h: Option<ClassH>,
    /// Firmware control of global enable over GPIO.
    pub gpio_enable: bool,
}
impl Options {
    pub(crate) fn valid(self) -> bool {
        self.pads[0].is_none_or(|p| p.function < 4)
            && self.pads[1].is_none_or(|p| p.function < 8)
            && self.hiz.is_none_or(|v| v < 4)
            && self.warn.is_none_or(|v| v < 4)
            && self.soft_ramp < 8
            && self.gate_mask.is_none_or(|v| v < 64)
            && self.gate.is_none_or(|v| v.threshold < 8 && v.delay < 8)
            && self
                .dsp_gate
                .is_none_or(|v| v.threshold < 8 && v.delay < 16)
            && self.class_h.is_none_or(|v| {
                v.depth < 8 && v.headroom < 128 && v.weak_delay < 8 && v.weak_threshold < 16
            })
    }
}
/// Per-chip electrical settings and timing policy.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Converter components and current limit.
    pub boost: Boost,
    /// Optional analogue and pad settings.
    pub options: Options,
    /// Wait policy.
    pub timeouts: Timeouts,
    /// Hibernation retries.
    pub retries: Retries,
}

impl Config {
    /// Use Linux delays with caller-selected boost components.
    pub fn new(boost: Boost) -> Self {
        Self {
            boost,
            options: Options::default(),
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// One physical amplifier. No adapter, firmware or payload ownership.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) detected: Option<Detected>,
    pub(crate) stream: Option<Stream>,
    pub(crate) dsp: Option<Algorithm>,
    pub(crate) limit: Option<u8>,
    pub(crate) pending: crate::update::Pending,
    pub(crate) cache: power::Cache,
}
/// All-ones is not a valid status or chip identifier.
pub(crate) fn live(word: u32) -> Result<u32> {
    if word == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(word)
    }
}
pub(crate) async fn wait<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    reg: Register,
    mask: u32,
    want: u32,
    label: Wait,
    bound: Bound,
) -> Result<u32> {
    let mut pace = Paced::start(h, label, bound);
    loop {
        let v = live(io.read(h, reg).await?)?;
        if v & mask == want {
            return Ok(pace.ready(v));
        }
        pace.not_yet(v).await?;
    }
}
impl Controller {
    /// Validate settings without touching the device.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.boost.encode().is_none() {
            return Err(Error::Invalid(Invalid::Boost));
        }
        if !cfg.options.valid() || cfg.retries.wake == 0 {
            return Err(Error::Invalid(Invalid::Options));
        }
        Ok(Self::fresh(&cfg, State::Attached))
    }
    fn fresh(cfg: &Config, state: State) -> Self {
        Self {
            cfg: *cfg,
            state,
            detected: None,
            stream: None,
            dsp: None,
            limit: None,
            pending: crate::update::Pending::Idle,
            cache: power::Cache::new(),
        }
    }
    fn begin<H: Diag + ?Sized>(&mut self, h: &H) {
        *self = Self::fresh(&self.cfg, self.state);
        enter(h, &mut self.state, State::Starting);
    }
    /// Last transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Silicon and OTP identity.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Programmed ASP stream.
    pub const fn stream(&self) -> Option<Stream> {
        self.stream
    }
    /// Firmware loaded in the current power cycle.
    pub const fn firmware(&self) -> Option<Algorithm> {
        self.dsp
    }
    pub(crate) fn finish<H: Diag + ?Sized, V>(
        &mut self,
        h: &H,
        next: State,
        r: Result<V>,
    ) -> Result<V> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { next } else { State::Failed },
        );
        r
    }
    pub(crate) fn check_idle(&self) -> Result<()> {
        if matches!(self.state, State::Ready | State::Configured) {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Invalidate all cached state after an externally driven reset. For
    /// a shared line, quiesce all users, pulse the line once, then call
    /// this on each affected controller after both delays have elapsed.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        *self = Self::fresh(&self.cfg, self.state);
        enter(h, &mut self.state, State::Reset);
    }
    /// Pulse a logical reset line without reading it back. Keep supplies
    /// stable. Complete a fresh reset after failure or cancellation.
    pub async fn reset<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        pin: Line<G::Pin>,
    ) -> Result<()> {
        self.begin(h);
        let t = self.cfg.timeouts;
        let r = pin
            .pulse(g, h, t.reset, t.release)
            .await
            .map_err(|_| Error::Device(Fault::Gpio));
        self.finish(h, State::Reset, r)
    }
    /// Like [`Self::reset`] for push-pull outputs with reliable immediate
    /// readback. Confirm both edges before starting the respective delay.
    pub async fn reset_checked<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        pin: Line<G::Pin>,
    ) -> Result<()>
    where
        G::Error: hw::error::BusError,
    {
        self.begin(h);
        let t = self.cfg.timeouts;
        let r = pin
            .pulse_checked(g, h, t.reset, t.release)
            .await
            .map_err(|e| match e {
                hw::Kind::Gone => Error::Gone,
                _ => Error::Device(Fault::Gpio),
            });
        self.finish(h, State::Reset, r)
    }
    /// Initialize after a hardware reset, including silicon errata,
    /// factory calibration, internal DSP signal sources and converter.
    /// linux: cs35l41_probe, cs35l41_component_probe.
    pub async fn start<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<Detected> {
        if !matches!(self.state, State::Attached | State::Reset | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.begin(h);
        let r = power::initialize(io, h, &self.cfg).await;
        self.detected = r.as_ref().ok().copied();
        self.finish(h, State::Ready, r)
    }
    /// Select frame geometry and clock source. Keep the audio path
    /// muted while programming. linux: cs35l41_component_set_sysclk,
    /// cs35l41_pcm_hw_params and cs35l41_set_dai_fmt.
    pub async fn configure<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        stream: Stream,
    ) -> Result<()> {
        self.check_idle()?;
        let fields = stream.fields()?;
        enter(h, &mut self.state, State::Starting);
        let r = serial(io, h, stream, fields).await;
        if r.is_ok() {
            self.stream = Some(stream);
        }
        self.finish(h, State::Configured, r)
    }
    /// Check the live PLL status once the reference has been enabled.
    pub async fn wait_lock<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Configured | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        wait(
            io,
            h,
            IRQ1_RAW_STATUS3,
            2,
            2,
            Wait::Lock,
            self.cfg.timeouts.lock,
        )
        .await?;
        Ok(())
    }
    /// Activate ASP RX/TX and the requested output. The host must have
    /// started the reference clock. The signal path stays muted until
    /// the converter is settled and its fault status is clear.
    pub async fn play<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        output: Output,
        level: Level,
    ) -> Result<()> {
        if self.state != State::Configured {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settled()?;
        let stream = self.stream.ok_or(Error::Invalid(Invalid::State))?;
        let fields = stream.fields()?;
        let codes = level.encode().ok_or(Error::Invalid(Invalid::Level))?;
        if ((fields.dsp || output == Output::Protected) && self.dsp.is_none())
            || (output == Output::Monitor && fields.lanes == 0)
        {
            return Err(Error::Invalid(Invalid::Route));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.enable(io, h, output, codes, fields).await;
        self.finish(h, State::Running, r)
    }
    async fn enable<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        output: Output,
        codes: (u32, u32),
        fields: Fields,
    ) -> Result<()> {
        check_protection(io, h).await?;
        checked(io, h, AMP_OUT_MUTE, 0x10, 0x10).await?;
        volume(io, h, codes).await?;
        let use_dsp = output == Output::Protected || fields.dsp;
        let active = output != Output::Monitor;
        checked(
            io,
            h,
            DAC_PCM1_SRC,
            0x7f,
            if output == Output::Protected { 0x32 } else { 8 },
        )
        .await?;
        io.update(h, SP_ENABLES, 0x0003_000f, fields.lanes | 0x0003_0000)
            .await?;
        let adcs = fields.adcs | if use_dsp { 0x3700 } else { 0 };
        io.update(h, PWR_CTRL2, 0x3701, adcs | u32::from(active))
            .await?;
        if use_dsp {
            self.resume_dsp(io, h).await?;
        }
        if active {
            power::output_patch(io, h, true).await?;
            if use_dsp {
                io.write(h, DSP_VIRT1_MBOX_8, u32::from(self.cfg.options.gpio_enable))
                    .await?;
            }
        }
        io.update(h, PWR_CTRL1, 1, 1).await?;
        hw::wait::delay(h, self.cfg.timeouts.power_up).await;
        if live(io.read(h, PWR_CTRL1).await?)? & 1 == 0 {
            return Err(Error::Device(Fault::Readback(PWR_CTRL1.offset)));
        }
        check_protection(io, h).await?;
        if active {
            checked(io, h, AMP_OUT_MUTE, 0x10, 0).await?;
        }
        Ok(())
    }
    /// Change the boost peak limit within the platform ceiling. Return
    /// the effective current in mA. The setting survives B2 hibernation
    /// until the next cold initialization. Passive peers share another
    /// converter and cannot change its limit. After an interrupted write,
    /// retry with an authorized setting or shut down and reinitialize.
    pub async fn peak_limit<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        peak_ma: u16,
    ) -> Result<u16> {
        if !matches!(
            self.state,
            State::Ready | State::Configured | State::Running
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        if !matches!(self.pending, crate::update::Pending::Limit) {
            self.settled()?;
        }
        if self.cfg.boost.sharing == Sharing::Passive {
            return Err(Error::Invalid(Invalid::Route));
        }
        let code = self
            .cfg
            .boost
            .limit(peak_ma)
            .ok_or(Error::Invalid(Invalid::Boost))?;
        // A cancelled transfer may already have changed the hardware.
        // Keep muting and shutdown accessible, but never reapply a stale
        // cache entry on wake or allow new playback before confirmation.
        self.pending = crate::update::Pending::Limit;
        checked(io, h, BSTCVRT_PEAK_CUR, 0x7f, u32::from(code)).await?;
        self.limit = Some(code);
        self.pending = crate::update::Pending::Idle;
        Ok(800 + u16::from(code) * 50)
    }

    /// Set the two configurable DSP receive muxes between streams.
    /// The remaining six inputs retain the chip-specific monitor routes.
    /// linux: cs35l41_dsprx1_enum and cs35l41_dsprx2_enum.
    pub async fn dsp_inputs<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        inputs: [crate::Source; 2],
    ) -> Result<()> {
        self.check_idle()?;
        self.settled()?;
        let next = self.state;
        enter(h, &mut self.state, State::Starting);
        let result = async {
            for (i, source) in inputs.into_iter().enumerate() {
                checked(io, h, DSP1_RX1_SRC.at(i, 4), 0x7f, source as u32).await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, next, result)
    }

    /// Digital silence or restored signal. The ASP clocks keep running.
    pub async fn mute<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        mute: bool,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        if !mute {
            self.settled()?;
            if live(io.read(h, PWR_CTRL2).await?)? & 1 == 0 {
                return Err(Error::Invalid(Invalid::Route));
            }
            check_protection(io, h).await?;
        }
        checked(io, h, AMP_OUT_MUTE, 0x10, u32::from(mute) << 4).await
    }
    /// Apply an application-selected gain and attenuation.
    pub async fn volume<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        level: Level,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settled()?;
        let fields = level.encode().ok_or(Error::Invalid(Invalid::Level))?;
        // On an active path, do not transiently combine increased gain
        // with the old, potentially louder digital setting.
        let previous = live(io.read(h, AMP_GAIN_CTRL).await?)? & 0x3e0;
        if fields.1 > previous {
            checked(io, h, AMP_DIG_VOL_CTRL, 0x3ff8, fields.0).await?;
            checked(io, h, AMP_GAIN_CTRL, 0x3e0, fields.1).await
        } else {
            volume(io, h, fields).await
        }
    }
    /// Pause playback and wait for PDN_DONE. Keeps configuration and
    /// firmware resident. linux: cs35l41_main_amp_event POST_PMD.
    pub async fn stop<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.quiesce(io, h).await;
        self.finish(h, State::Configured, r)
    }
    async fn quiesce<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        checked(io, h, AMP_OUT_MUTE, 0x10, 0x10).await?;
        if self.dsp.is_some() {
            self.pause_dsp(io, h).await?;
            io.write(h, DSP_VIRT1_MBOX_8, 0).await?;
        }
        if live(io.read(h, PWR_CTRL1).await?)? & 1 != 0 {
            // Clear a stale completion before requesting power-down.
            io.write(h, IRQ1_STATUS1, irq::PDN_DONE).await?;
            io.update(h, PWR_CTRL1, 1, 0).await?;
            wait(
                io,
                h,
                IRQ1_STATUS1,
                irq::PDN_DONE,
                irq::PDN_DONE,
                Wait::PowerDown,
                self.cfg.timeouts.power_down,
            )
            .await?;
            io.write(h, IRQ1_STATUS1, irq::PDN_DONE).await?;
        }
        io.update(h, PWR_CTRL2, 0x3701, 0).await?;
        io.update(h, SP_ENABLES, 0x0003_000f, 0).await?;
        power::output_patch(io, h, false).await?;
        if self.cfg.boost.sharing == Sharing::Passive {
            io.update(h, PWR_CTRL3, 0x100, 0).await?;
            io.write(h, GPIO_PAD_CONTROL, 0x0200_0000).await?;
        }
        Ok(())
    }
    /// Stop playback, mask IRQs and stop the DSP before power removal.
    pub async fn shutdown<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Running {
            self.stop(io, h).await?;
        }
        self.check_idle()?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            for i in 0..4 {
                io.write(h, IRQ1_MASK1.at(i, 4), u32::MAX).await?;
            }
            if self.dsp.is_some() {
                self.halt(io, h).await?;
            }
            io.update(h, PWR_CTRL2, 0x3731, 0).await
        }
        .await;
        if r.is_ok() {
            self.stream = None;
            self.dsp = None;
            self.pending = crate::update::Pending::Idle;
        }
        self.finish(h, State::Stopped, r)
    }
}
pub(crate) async fn check_protection<
    T: Transport<Error = Error> + ?Sized,
    H: Sleep + Diag + ?Sized,
>(
    io: &mut T,
    h: &H,
) -> Result<()> {
    let err = live(io.read(h, IRQ1_STATUS1).await?)? & irq::PROTECTION;
    if err == 0 {
        Ok(())
    } else {
        Err(Error::Device(Fault::Protection(err)))
    }
}
async fn volume<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    (volume, gain): (u32, u32),
) -> Result<()> {
    checked(io, h, AMP_GAIN_CTRL, 0x3e0, gain).await?;
    checked(io, h, AMP_DIG_VOL_CTRL, 0x3ff8, volume).await
}
/// Confirm critical settings before enabling an output stage. A missed
/// gain, routing or mute write can expose the load to the previous level.
pub(crate) async fn checked<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    reg: Register,
    mask: u32,
    v: u32,
) -> Result<()> {
    io.update(h, reg, mask, v).await?;
    if live(io.read(h, reg).await?)? & mask != v {
        return Err(Error::Device(Fault::Readback(reg.offset)));
    }
    Ok(())
}
pub(crate) async fn serial<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    stream: Stream,
    f: Fields,
) -> Result<()> {
    for (mask, value) in [
        (0x800, 0x800),
        (0x7e0, u32::from(f.clock) << 5),
        (0x10, 0),
        (7, stream.reference.source as u32),
        (0x800, 0),
        (0x10, 0x10),
    ] {
        io.update(h, PLL_CLK_CTRL, mask, value).await?;
    }
    // linux: cs35l41_exit_hibernate restores this index when the
    // serial bit clock drives the reference PLL.
    if stream.reference.source == crate::Reference::Serial {
        checked(io, h, SP_RATE_CTRL, 0x3f, u32::from(f.clock)).await?;
    }
    io.write(h, TST_FS_MON0, f.monitor).await?;
    io.update(h, GLOBAL_CLK_CTRL, 0x1f, u32::from(f.rate))
        .await?;
    io.update(h, SP_FORMAT, 0xffff_0755, f.format).await?;
    for reg in [SP_RX_WL, SP_TX_WL] {
        io.update(h, reg, 0x3f, u32::from(f.word)).await?;
    }
    checked(io, h, SP_FRAME_RX_SLOT, 0x3f3f, f.rx).await?;
    checked(io, h, SP_FRAME_TX_SLOT, 0x3f3f_3f3f, f.tx).await?;
    for (i, lane) in stream.tx.iter().enumerate() {
        if let Some(lane) = lane {
            checked(io, h, ASP_TX1_SRC.at(i, 4), 0x7f, lane.source as u32).await?;
        }
    }
    if live(io.read(h, SP_FORMAT).await?)? & 0xffff_0755 != f.format {
        return Err(Error::Device(Fault::Readback(SP_FORMAT.offset)));
    }
    Ok(())
}
