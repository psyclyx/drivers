//! Codec handoff, reset and initial settings.
//! linux: wcd939x_bind, wcd939x_soc_codec_probe and wcd939x_init_reg.
use crate::{
    Capture, Error, Events, Fault, Invalid, Playback, Result, Unsupported,
    bias::{Bias, Votes, voltage},
    error::{BUSY, STATE, bus},
    headset::Detector,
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

/// Silicon revision of the WCD9395 die.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Revision {
    /// Version 1.0.
    V1p0,
    /// Version 1.1.
    V1p1,
    /// Version 2.0.
    V2p0,
}
impl Revision {
    /// Decode the second identity byte and the amplifier status that
    /// tells the first two steppings apart. linux: wcd939x_bind.
    pub const fn decode(id1: u8, status: u8) -> Result<Self> {
        match (id1, status & 3) {
            (0, 0) => Ok(Self::V1p0),
            (0, _) => Ok(Self::V1p1),
            (1, _) => Ok(Self::V2p0),
            (id, _) => Err(Error::Unsupported(Unsupported::Revision(id))),
        }
    }
}
/// Codec silicon information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Chip ID with ID0 as the least significant byte.
    pub chip: u32,
    /// Silicon revision.
    pub revision: Revision,
}
/// Logical numbers from two link managers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Links {
    /// Playback peripheral.
    pub rx: Number,
    /// Capture and register peripheral.
    pub tx: Number,
}
/// Codec settling times.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Reset pulse.
    pub reset: Duration,
    /// Post-reset enumeration settle.
    pub boot: Duration,
    /// Bandgap precharge.
    pub bias: Duration,
    /// Microphone supply startup.
    pub bias_on: Duration,
    /// Microphone voltage change.
    pub voltage: Duration,
    /// Compander clock startup.
    pub compander_clock: Duration,
    /// Compander or earpiece converter startup.
    pub compander: Duration,
    /// Flyback stage delay.
    pub flyback: Duration,
    /// Internal regulator settle.
    pub buck: Duration,
    /// Headphone reference startup.
    pub reference: Duration,
    /// Amplifier settling time without companding.
    pub headphone: Duration,
    /// Amplifier settling time with companding.
    pub compressed: Duration,
    /// Earpiece startup and clock release.
    pub ear_start: Duration,
    /// Earpiece shutdown.
    pub ear_stop: Duration,
    /// Microphone contact settle before a headset conversion.
    pub mic_settle: Duration,
    /// Headset conversion.
    pub adc: Bound,
}
impl Timeouts {
    /// Linux minimum delays.
    pub const LINUX: Self = Self {
        reset: us(20),
        boot: ms(10),
        bias: ms(10),
        bias_on: ms(1),
        voltage: ms(2),
        compander_clock: us(250),
        compander: ms(5),
        flyback: us(100),
        buck: us(500),
        reference: us(2500),
        headphone: ms(20),
        compressed: ms(7),
        ear_start: ms(6),
        ear_stop: ms(7),
        mic_settle: ms(10),
        adc: Bound::new(us(3600), us(600)),
    };
}
/// Voltage settings and analog event policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Requested microphone voltages in millivolts.
    pub micbias_mv: [u16; 4],
    /// Always-enabled protection events.
    pub protection: Events,
    /// Enable the headphone surge detectors. Boards with a protected
    /// USB-C switch turn them off (`qcom,wcd-disable-legacy-surge`).
    pub surge: bool,
    /// Device timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// Enable short-circuit, overcurrent and surge indications.
    pub const fn new(micbias_mv: [u16; 4]) -> Self {
        Self {
            micbias_mv,
            protection: Events::PROTECTION,
            surge: true,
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
    /// Reading identity and programming settings.
    Starting,
    /// Ready for control or data streams.
    Running,
    /// Analog transition in progress.
    Changing,
    /// Interrupts off, links released.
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
#[derive(Clone, Copy)]
enum Receiver {
    Unbound,
    Bound(Option<u64>),
}
/// Codec state. Rebind both links after reset or unplanned power loss.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    silicon: Option<Detected>,
    links: Option<Links>,
    tx_generation: Option<u64>,
    rx_generation: Receiver,
    pub(crate) playing: Option<Playback>,
    pub(crate) recording: Option<Capture>,
    pub(crate) bias: [Votes; 4],
    pub(crate) headset: Option<Detector>,
    pub(crate) events: Events,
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
            playing: None,
            recording: None,
            bias: [Votes::OFF; 4],
            headset: None,
            events: Events::NONE,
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
    /// Pin or check both SoundWire enumerations after [`Self::start`].
    /// The transmit manager owns the register window. A changed TX
    /// assignment invalidates the entire controller. RX loss blocks
    /// normal operation but leaves TX available for [`Self::emergency_stop`].
    /// Playback also binds RX on first use.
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
        self.settle(h, State::Running, result)
    }
    fn settle<H: Diag + ?Sized, T>(&mut self, h: &H, to: State, result: Result<T>) -> Result<T> {
        let to = if result.is_ok() { to } else { State::Failed };
        enter(h, &mut self.state, to);
        result
    }
    fn invalidate<H: Diag + ?Sized>(&mut self, h: &H, to: State) {
        *self = Self::fresh(&self.cfg, self.state);
        enter(h, &mut self.state, to);
    }
    /// Retire both links and all codec votes without accessing the bus.
    /// If TX is still reachable, mute the output drivers first with
    /// [`Self::emergency_stop`]. Keep supplies on through reset, then
    /// re-enumerate both links and start again.
    ///
    /// linux: wcd939x_event_notify BOLERO_SLV_EVT_SSR_DOWN and SSR_UP.
    pub fn offline<H: Diag + ?Sized>(&mut self, h: &H) {
        self.invalidate(h, State::Failed);
    }
    /// Enter [`Self::offline`] and hold the codec in reset while LPASS is
    /// unavailable or the phone sleeps. Even a failed request retires the
    /// old links. Run [`Self::reset`] afterwards for the full pulse.
    pub fn hold_reset<G: Gpio + ?Sized, H: Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        line: Line<G::Pin>,
    ) -> Result<()> {
        self.offline(h);
        line.write(g, true).map_err(|_| Error::Device(Fault::Gpio))
    }
    /// Invalidate all cached state after an external pulse. Call only
    /// after both delays and a confirmed release.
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
        let result = line
            .pulse(g, h, t.reset, t.boot)
            .await
            .map_err(|_| Error::Device(Fault::Gpio));
        self.settle(h, State::Attached, result)
    }
    async fn identify<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        io: &mut Io<'_, B, H>,
    ) -> Result<Detected> {
        let mut data = [0; 4];
        for (i, v) in data.iter_mut().enumerate() {
            *v = io.read(r::CHIP_ID0.at(i, 1)).await?;
        }
        let chip = u32::from_le_bytes(data);
        if chip == 0 || chip == u32::MAX {
            return Err(Error::Device(Fault::Identity(chip)));
        }
        let status = io.read(r::STATUS_REG_1).await?;
        Ok(Detected {
            chip,
            revision: Revision::decode(data[1], status)?,
        })
    }
    async fn initialize<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
    ) -> Result<()> {
        let d = Self::identify(io).await?;
        for i in 0..3 {
            io.write(r::INTR_LEVEL_0.at(i, 1), 0).await?;
        }
        self.mask(io, Events::NONE).await?;
        for (supply, mv) in Bias::ALL.into_iter().zip(self.cfg.micbias_mv) {
            io.set(supply.reg(), 0x3f, voltage(mv)?).await?;
        }
        io.set(r::BIAS, 0x80, 0x80).await?;
        io.set(r::BIAS, 0x40, 0x40).await?;
        delay(io.h, self.cfg.timeouts.bias).await;
        io.steps(&[
            (r::BIAS, 0x40, 0),
            (r::RDAC_HD2_CTL_L, 0x3f, 0x15),
            (r::RDAC_HD2_CTL_L.at(1, 1), 0x3f, 0x15),
            (r::CDC_DMIC_CTL, 0x02, 0x02),
            (r::TXFE_ICTRL_STG2CASC_ULP, 0xf0, 0x10),
            (r::TXFE_ICTRL_STG2CASC_ULP, 0x0f, 0x04),
            (r::TXFE_ICTRL_STG2MAIN_ULP, 0x1f, 0x08),
        ])
        .await?;
        for i in 0..4 {
            io.set(r::MICB1_TEST_CTL_1.at(i, 3), 0xe0, 0xe0).await?;
        }
        io.set(r::TEST_BLK_EN2, 0x01, 0).await?;
        io.bits(r::SURGE_EN, 0xc0, self.cfg.surge).await?;
        io.set(r::HPH_OCP_CTL, 0x10, 0x10).await?;
        io.set(r::HPH_OCP_CTL, 0x02, 0x02).await?;
        if d.revision != Revision::V2p0 {
            io.write(r::CFG0, 0x05).await?;
        }
        // The 1 MOhm detector pull-up stays off without a headset.
        io.set(r::ZDET_BIAS_CTL, 0x80, 0x80).await?;
        self.mask(io, self.cfg.protection).await?;
        self.silicon = Some(d);
        Ok(())
    }
    /// Read identity, configure interrupt masks, ramp bias and apply the
    /// initial settings. The reset line must already be released.
    pub async fn start<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        links: Links,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.tx_generation = tx.assignment(links.tx);
        self.rx_generation = Receiver::Unbound;
        enter(h, &mut self.state, State::Starting);
        let result = async {
            self.initialize(&mut Io::new(tx, h, links.tx)).await?;
            Self::deliver(tx, h, links, wire::IMPLEMENTATION).await?;
            self.links = Some(links);
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    async fn deliver<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        tx: &mut B,
        h: &H,
        links: Links,
        on: u8,
    ) -> Result<()> {
        Client(links.tx)
            .update(tx, h, wire::MASK1, wire::IMPLEMENTATION, on)
            .await
            .map_err(bus)?;
        Ok(())
    }
    /// Disable interrupt delivery and release both logical numbers. Stop
    /// audio, disarm the headset and release explicit bias requests first. Linux keeps the
    /// bandgap on until reset, so use [`Self::hold_reset`] to power down.
    pub async fn stop<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.playing.is_some()
            || self.recording.is_some()
            || self.headset.is_some()
            || self.bias != [Votes::OFF; 4]
        {
            return Err(BUSY);
        }
        let links = self.begin(tx, h)?;
        let result = async {
            Self::deliver(tx, h, links, 0).await?;
            self.mask(&mut Io::new(tx, h, links.tx), Events::NONE)
                .await?;
            self.links = None;
            Ok(())
        }
        .await;
        self.settle(h, State::Stopped, result)
    }
}
