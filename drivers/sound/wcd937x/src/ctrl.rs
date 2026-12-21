//! Codec handoff, reset and trim sequence.
//! linux: wcd937x_bind, wcd937x_soc_codec_probe and wcd937x_init_reg.
use crate::{
    Capture, Error, Events, Fault, Headset, Invalid, Jack, Playback, Result, Unsupported,
    bias::{Votes, voltage},
    error::{BUSY, STATE, bus},
    io::Io,
    regs as r,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::delay,
};
use soundwire::{Bus, Client, Number, wire};

/// Codec variant from DIGITAL_EFUSE_REG_0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Variant {
    /// Two analog microphone paths.
    Wcd9370 = 0,
    /// Third ADC and six digital microphone channels.
    Wcd9375 = 5,
}

impl Variant {
    /// Decode the four-bit variant field.
    pub const fn decode(fuse: u8) -> Result<Self> {
        match (fuse >> 1) & 15 {
            0 => Ok(Self::Wcd9370),
            5 => Ok(Self::Wcd9375),
            id => Err(Error::Unsupported(Unsupported::Variant(id))),
        }
    }
}
/// Codec silicon information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Chip ID with ID0 as the least significant byte.
    pub chip: u32,
    /// Codec variant.
    pub variant: Variant,
    /// Fabrication process code.
    pub process: u8,
    /// Process revision.
    pub step: u8,
    /// Sleep control trim nibble.
    pub trim: u8,
}

impl Detected {
    /// Effective SLEEP_CTL trim. Older silicon uses a fixed setting.
    pub const fn sleep_trim(self) -> u8 {
        if self.process == 2 || self.step > 9 {
            self.trim & 0x0e
        } else {
            14
        }
    }
}
/// Logical numbers from two link managers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Links {
    /// Playback peripheral.
    pub rx: Number,
    /// Capture and register peripheral.
    pub tx: Number,
}

/// Codec power and detector timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Reset pulse.
    pub reset: Duration,
    /// Post-reset enumeration settle.
    pub boot: Duration,
    /// Sleep control stage delay.
    pub sleep: Duration,
    /// Bandgap startup.
    pub bias: Duration,
    /// Voltage change settle.
    pub voltage: Duration,
    /// Minimum wait after external buck enable.
    pub supply: Duration,
    /// Compander startup.
    pub compander: Duration,
    /// Flyback stage delay.
    pub flyback: Duration,
    /// Internal regulator settle.
    pub buck: Duration,
    /// Amplifier settling time without companding.
    pub headphone: Duration,
    /// Amplifier settling time with companding.
    pub compressed: Duration,
    /// Earpiece startup.
    pub ear_start: Duration,
    /// Earpiece shutdown.
    pub ear_stop: Duration,
    /// Earpiece discharge.
    pub ear_discharge: Duration,
    /// Auxiliary output startup.
    pub aux_start: Duration,
    /// Auxiliary output shutdown.
    pub aux_stop: Duration,
    /// Auxiliary clock release delay.
    pub aux_clock: Duration,
    /// Headset ADC completion.
    pub adc: Bound,
    /// Headset microphone settling time.
    pub mic_settle: Duration,
    /// Mechanical contact settling time.
    pub mechanical: Duration,
    /// Impedance result valid or discharged.
    pub ramp: Bound,
    /// Accept a nonzero partial result after this many status reads.
    /// Zero disables the fallback. The elapsed ramp bound still applies.
    pub partial_reads: u16,
    /// Extra settling time for a partial impedance ramp.
    pub partial_settle: Duration,
    /// Surge protection settle time.
    pub surge: Duration,
    /// Button suppression after insertion.
    pub button: Duration,
}

impl Timeouts {
    /// Linux minimum delays. Bound the detector loops in elapsed
    /// time including the individual SoundWire register transactions.
    pub const LINUX: Self = Self {
        reset: us(20),
        boot: us(15_020),
        sleep: ms(1),
        bias: ms(10),
        voltage: ms(2),
        supply: us(200),
        compander: ms(5),
        flyback: us(100),
        buck: us(500),
        headphone: ms(20),
        compressed: ms(7),
        ear_start: ms(6),
        ear_stop: ms(7),
        ear_discharge: ms(10),
        aux_start: ms(1),
        aux_stop: ms(2),
        aux_clock: ms(6),
        adc: Bound::new(ms(20), us(600)),
        mic_settle: ms(10),
        mechanical: ms(20),
        ramp: Bound::new(ms(900), us(100)),
        partial_reads: 900,
        partial_settle: ms(5),
        surge: ms(1),
        button: ms(250),
    };
}
/// Voltage settings and analog event policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Requested voltages in millivolts.
    pub micbias_mv: [u16; 3],
    /// Always-enabled protection events.
    pub protection: Events,
    /// Rearms per enabled headphone side in one playback session.
    /// Set zero to stop immediately on any overcurrent.
    pub ocp_retries: u8,
    /// Device timing.
    pub timeouts: Timeouts,
}

impl Config {
    /// Enable short-circuit, overcurrent and surge indications.
    pub const fn new(micbias_mv: [u16; 3]) -> Self {
        Self {
            micbias_mv,
            protection: Events::PROTECTION,
            ocp_retries: 20,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Constructed or externally reset.
    Attached,
    /// Reset pulse and stabilization.
    Reset,
    /// Reading identity and programming trims.
    Starting,
    /// Ready for control or data streams.
    Running,
    /// Analog transition in progress.
    Changing,
    /// Bias and detector off.
    Stopped,
    /// Reset required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Starting => Handoff,
        Running => Running,
        Changing => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
enum Receiver {
    Unbound,
    Bound(Option<u64>),
}
/// Codec state. Rebind both links after reset or unplanned power loss.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) silicon: Option<Detected>,
    pub(crate) links: Option<Links>,
    tx_generation: Option<u64>,
    rx_generation: Receiver,
    pub(crate) delivery: crate::irq::Delivery,
    pub(crate) playing: Option<Playback>,
    pub(crate) recording: Option<Capture>,
    pub(crate) bias: [Votes; 3],
    pub(crate) events: Events,
    pub(crate) ocp: [u8; 2],
    pub(crate) headset: Option<Headset>,
    pub(crate) jack: Jack,
    pub(crate) load: Option<crate::Impedance>,
    pub(crate) pressed: Option<u8>,
    pub(crate) inserted: Option<hw::Instant>,
}
impl Controller {
    /// Validate settings without performing any I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        for mv in cfg.micbias_mv {
            voltage(mv)?;
        }
        if !Events::PROTECTION.contains(cfg.protection) {
            return Err(Error::Invalid(Invalid::Irq));
        }
        Ok(Self::fresh(&cfg, State::Attached))
    }
    fn fresh(cfg: &Config, state: State) -> Self {
        Self {
            cfg: *cfg,
            state,
            silicon: None,
            links: None,
            tx_generation: None,
            rx_generation: Receiver::Unbound,
            delivery: crate::irq::Delivery::default(),
            playing: None,
            recording: None,
            bias: [Votes::OFF; 3],
            events: Events::NONE,
            ocp: [0; 2],
            headset: None,
            jack: Jack::Absent,
            load: None,
            pressed: None,
            inserted: None,
        }
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Voltage, timing and protection settings.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Silicon details since the last startup.
    pub const fn detected(&self) -> Option<Detected> {
        self.silicon
    }
    /// Current client bindings.
    pub const fn links(&self) -> Option<Links> {
        self.links
    }
    /// Current playback settings.
    pub const fn playback(&self) -> Option<Playback> {
        self.playing
    }
    /// Current recording settings.
    pub const fn capture(&self) -> Option<Capture> {
        self.recording
    }
    pub(crate) fn running(&self) -> Result<Links> {
        if self.state != State::Running {
            return Err(STATE);
        }
        self.links.ok_or(STATE)
    }
    pub(crate) fn check_tx<B: Bus + ?Sized, H: Diag + ?Sized>(
        &mut self,
        tx: &B,
        h: &H,
    ) -> Result<Links> {
        let links = self.links.ok_or(STATE)?;
        if tx.assignment(links.tx) != self.tx_generation {
            self.offline(h);
            return Err(Error::Gone);
        }
        Ok(links)
    }
    /// Pin or check both SoundWire enumerations after [Self::start].
    /// The transmit manager owns the register window. A changed TX
    /// generation invalidates the entire controller. RX loss blocks
    /// normal operation but leaves TX available for [Self::emergency_stop].
    ///
    /// Playback also binds RX on first use. Retire stale assignments
    /// explicitly on detach, manager replacement, or resets on buses
    /// without generation support, even if the numbers are unchanged.
    pub fn bind_links<T: Bus + ?Sized, R: Bus + ?Sized, H: Diag + ?Sized>(
        &mut self,
        tx: &T,
        rx: &R,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        let links = self.check_tx(tx, h)?;
        let generation = rx.assignment(links.rx);
        if let Receiver::Bound(old) = self.rx_generation
            && old != generation
        {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Gone);
        }
        self.rx_generation = Receiver::Bound(generation);
        Ok(())
    }
    pub(crate) fn begin<B: Bus + ?Sized, H: Diag + ?Sized>(
        &mut self,
        tx: &B,
        h: &H,
    ) -> Result<Links> {
        self.running()?;
        let links = self.check_tx(tx, h)?;
        enter(h, &mut self.state, State::Changing);
        Ok(links)
    }
    pub(crate) fn finish<H: Diag + ?Sized, T>(&mut self, h: &H, result: Result<T>) -> Result<T> {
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
    fn invalidate<H: Diag + ?Sized>(&mut self, h: &H, to: State) {
        self.delivery.retire();
        let mut fresh = Self::fresh(&self.cfg, self.state);
        fresh.delivery = core::mem::take(&mut self.delivery);
        *self = fresh;
        enter(h, &mut self.state, to);
    }
    fn finish_reset<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Attached
            } else {
                State::Failed
            },
        );
        r
    }
    /// Retire both links and all codec votes without accessing the bus.
    /// If TX is still reachable, mute the output drivers first with
    /// [`Self::emergency_stop`]. Keep supplies on through reset, discard
    /// pending interrupts, re-enumerate both links, start and re-arm any
    /// headset detector. Restore routes only after recovering the macros.
    ///
    /// linux: wcd937x.c BOLERO_SLV_EVT_SSR_DOWN / BOLERO_SLV_EVT_SSR_UP.
    pub fn offline<H: Diag + ?Sized>(&mut self, h: &H) {
        self.invalidate(h, State::Failed);
    }
    fn reset_error(e: hw::Kind) -> Error {
        match e {
            hw::Kind::Gone => Error::Gone,
            _ => Error::Device(Fault::Gpio),
        }
    }
    /// Enter [`Self::offline`] and hold the codec in reset while LPASS is
    /// unavailable. Use a push-pull line with immediate level readback.
    /// Even a failed request retires the old links. After restoring clocks,
    /// run [`Self::reset_checked`] for the full assertion and boot delays.
    pub fn hold_reset_checked<G: Gpio + ?Sized, H: Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        line: Line<G::Pin>,
    ) -> Result<()>
    where
        G::Error: hw::error::BusError,
    {
        self.offline(h);
        line.write_checked(g, true).map_err(Self::reset_error)
    }
    /// Invalidate all cached state after an external pulse. Call only
    /// after both delays and a confirmed release. As with [`Self::reset`],
    /// rebuild both bus schedules and rebind the peripherals.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.invalidate(h, State::Attached);
    }
    /// Toggle the hardware reset. Mute the macros first. Reset or
    /// disable both bus schedules externally before enabling a new path.
    /// Keep all supplies active through both delays. On cancellation or
    /// failure, repeat the complete pulse before releasing supplies.
    pub async fn reset<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        line: Line<G::Pin>,
    ) -> Result<()> {
        self.invalidate(h, State::Reset);
        let t = &self.cfg.timeouts;
        let r = line
            .pulse(g, h, t.reset, t.boot)
            .await
            .map_err(|_| Error::Device(Fault::Gpio));
        self.finish_reset(h, r)
    }
    /// Like [`Self::reset`] for push-pull outputs supporting immediate
    /// readback of both asserted and released levels.
    pub async fn reset_checked<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        line: Line<G::Pin>,
    ) -> Result<()>
    where
        G::Error: hw::error::BusError,
    {
        self.invalidate(h, State::Reset);
        let t = &self.cfg.timeouts;
        let r = line
            .pulse_checked(g, h, t.reset, t.boot)
            .await
            .map_err(Self::reset_error);
        self.finish_reset(h, r)
    }
    async fn identify<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        io: &mut Io<'_, B, H>,
    ) -> Result<Detected> {
        let mut data = [0; 4];
        for (i, v) in data.iter_mut().enumerate() {
            *v = io.read(r::DIGITAL_CHIP_ID0.at(i, 1)).await?;
        }
        let chip = u32::from_le_bytes(data);
        if chip == 0 || chip == u32::MAX {
            return Err(Error::Device(Fault::Identity(chip)));
        }
        let efuse = r::DIGITAL_EFUSE_REG_0;
        Ok(Detected {
            chip,
            variant: Variant::decode(io.read(efuse).await?)?,
            process: io.read(efuse.at(16, 1)).await?,
            step: io.read(efuse.at(17, 1)).await?,
            trim: io.read(efuse.at(29, 1)).await? & 15,
        })
    }
    async fn initialize<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
    ) -> Result<()> {
        let d = Self::identify(io).await?;
        for i in 0..3 {
            io.write(r::DIGITAL_INTR_LEVEL_0.at(i, 1), 0).await?;
        }
        self.mask(io, Events::NONE).await?;
        for (i, reg) in [r::ANA_MICB1, r::ANA_MICB2, r::ANA_MICB3]
            .into_iter()
            .enumerate()
        {
            io.set(reg, 0x3f, voltage(self.cfg.micbias_mv[i])?).await?;
        }
        io.set(r::SLEEP_CTL, 0x0e, d.sleep_trim()).await?;
        io.set(r::SLEEP_CTL, 0x80, 0x80).await?;
        delay(io.h, self.cfg.timeouts.sleep).await;
        io.set(r::SLEEP_CTL, 0x40, 0x40).await?;
        delay(io.h, self.cfg.timeouts.sleep).await;
        io.steps(&[
            (r::LDORXTX_CONFIG, 0x10, 0),
            (r::BIAS_VBG_FINE_ADJ, 0xf0, 0x80),
            (r::ANA_BIAS, 0x80, 0x80),
            (r::ANA_BIAS, 0x40, 0x40),
        ])
        .await?;
        delay(io.h, self.cfg.timeouts.bias).await;
        io.set(r::ANA_BIAS, 0x40, 0).await?;
        io.write(r::HPH_SURGE_HPHLR_SURGE_EN, 0xd9).await?;
        for i in 0..3 {
            io.write(r::MICB1_TEST_CTL_1.at(i, 3), 0xfa).await?;
        }
        for i in 0..3 {
            io.set(r::MICB1_TEST_CTL_2.at(i, 3), 0x38, 0).await?;
        }
        if d.process == 2 {
            io.set(r::HPH_NEW_INT_RDAC_HD2_CTL_L, 0x1f, 4).await?;
            io.set(r::HPH_NEW_INT_RDAC_HD2_CTL_R, 0x1f, 4).await?;
        }
        if d.process == 1 || d.process == 2 {
            io.set(r::BIAS_VBG_FINE_ADJ, 0xf0, 0xb0).await?;
        }
        if d.process == 2 {
            io.set(r::HPH_NEW_INT_RDAC_GAIN_CTL, 0xf0, 0x50).await?;
        }
        self.mask(io, self.cfg.protection).await?;
        self.silicon = Some(d);
        Ok(())
    }
    /// Read identity, configure interrupt masks, ramp bias and apply
    /// process-dependent trims. The reset line must already be released.
    pub async fn start<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        links: Links,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.delivery.retire();
        self.tx_generation = tx.assignment(links.tx);
        self.rx_generation = Receiver::Unbound;
        enter(h, &mut self.state, State::Starting);
        let result = async {
            self.initialize(&mut Io::new(tx, h, links.tx)).await?;
            Client(links.tx)
                .update(
                    tx,
                    h,
                    wire::MASK1,
                    wire::IMPLEMENTATION,
                    wire::IMPLEMENTATION,
                )
                .await
                .map_err(bus)?;
            self.links = Some(links);
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Disable SCP delivery, power down the idle analog codec and
    /// release both logical numbers. Stop headset detection and audio
    /// and release explicit bias requests first.
    pub async fn stop<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.playing.is_some()
            || self.recording.is_some()
            || self.headset.is_some()
            || self.bias != [Votes::OFF; 3]
        {
            return Err(BUSY);
        }
        let links = self.begin(tx, h)?;
        let result = async {
            Client(links.tx)
                .update(tx, h, wire::MASK1, wire::IMPLEMENTATION, 0)
                .await
                .map_err(bus)?;
            let mut io = Io::new(tx, h, links.tx);
            self.mask(&mut io, Events::NONE).await?;
            io.set(r::ANA_BIAS, 0xc0, 0).await?;
            io.set(r::SLEEP_CTL, 0xc0, 0).await?;
            self.links = None;
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}
