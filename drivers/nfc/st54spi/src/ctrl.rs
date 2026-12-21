//! ST54 SPI endpoint. linux: nfc/ese/st54spi.c.
use crate::{Counts, Invalid, Pins, Result, Signal, Unsupported, error::pin, pins::Connection};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::delay};
use spi::{Client, Spi, Transfer};
/// Wiring supported by st54spi_parse_dt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Power {
    /// External power sequencing, including ST54H.
    External,
    /// Dedicated ST54J enable on the reset line.
    St54Jse,
    /// ST54J combo pulse.
    St54J,
    /// ST54L reset without a chip enable.
    St54L,
    /// ST54L with separate chip enable.
    St54LEnable,
}

impl Power {
    /// Wire a separately controlled MOSI state.
    pub const fn switched(self) -> bool {
        matches!(self, Self::St54L | Self::St54LEnable)
    }
    /// Select whether this variant exposes a GPIO.
    pub const fn has(self, which: Signal) -> bool {
        match which {
            Signal::Reset => !matches!(self, Self::External),
            Signal::Enable => matches!(self, Self::St54LEnable),
        }
    }
}
/// What to do with a dedicated power line on release.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Release {
    /// Drop the local power request.
    Idle,
    /// Keep power for a second owner such as the NFC controller.
    Retain,
}

/// Power sequencing delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum reset hold.
    pub reset: Duration,
    /// ST54J combo settle.
    pub combo: Duration,
    /// ST54L settle.
    pub ready: Duration,
    /// Chip-enable low pulse.
    pub enable: Duration,
}

impl Timeouts {
    /// Lower bounds from st54spi_power_on and ST54SPI_CHIP_EN_PULSE_RESET.
    pub const LINUX: Self = Self {
        reset: ms(5),
        combo: ms(3),
        ready: ms(10),
        enable: ms(2),
    };
}
/// Platform resources and bus limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// SPI port, speed ceiling and mode.
    pub client: Client,
    /// Power wiring.
    pub power: Power,
    /// Maximum bytes per direction.
    pub limit: usize,
    /// Power sequencing bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// linux: bufsiz defaults to 4096.
    pub const fn new(client: Client, power: Power) -> Self {
        Self {
            client,
            power,
            limit: 4096,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No active session.
    New,
    /// Acquiring the pins.
    Starting,
    /// Power request dropped.
    Off,
    /// Chip enable low.
    Disabled,
    /// A pin transition is in progress.
    Resetting,
    /// Ready for a message.
    Ready,
    /// Chip or adapter may still be selected.
    Transferring,
    /// Recover required.
    Failed,
    /// Restoring pin state.
    Stopping,
    /// Session released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Starting => Handoff,
        Off => Configured,
        Disabled => Configured,
        Resetting => Reset,
        Ready => Running,
        Transferring => Running,
        Failed => Failed,
        Stopping => Configured,
        Stopped => Stopped,
    }
}
/// One exclusive secure-element session.
pub struct Controller {
    cfg: Config,
    client: Client,
    state: State,
    until: Option<hw::Instant>,
}
impl Controller {
    /// Validate speed and per-direction limits.
    pub const fn new(cfg: Config) -> Result<Self> {
        if cfg.client.max_hz == 0 || cfg.limit == 0 || cfg.limit > i32::MAX as usize {
            return Err(crate::Error::Invalid(Invalid::Client));
        }
        Ok(Self {
            cfg,
            client: cfg.client,
            state: State::New,
            until: None,
        })
    }
    /// Current transaction or power state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current SPI settings.
    pub const fn client(&self) -> Client {
        self.client
    }
    /// Change the eight-bit SPI mode or choose a lower speed for this
    /// session. The board-selected chip select and ceiling are retained.
    pub fn configure(&mut self, mode: spi::Mode, hz: u32) -> Result<()> {
        self.idle()?;
        if hz == 0 || hz > self.cfg.client.max_hz {
            return Err(Invalid::Client.into());
        }
        self.client.mode = mode;
        self.client.max_hz = hz;
        Ok(())
    }
    fn idle(&self) -> Result<()> {
        if matches!(self.state, State::Ready | State::Off | State::Disabled) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn closed(&self) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn line(&self, which: Signal) -> Result<()> {
        if !self.cfg.power.has(which) {
            return Err(Unsupported::Line.into());
        }
        Ok(())
    }
    /// Sample the logical GPIO, which may differ from the power request.
    pub fn level(&self, pins: &impl Pins, which: Signal) -> Result<bool> {
        self.idle()?;
        self.line(which)?;
        pins.get(which).map_err(pin)
    }
    /// Take an externally initialized session without pulsing shared reset.
    pub fn handoff(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.closed()?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Initialize and sequence the configured lines, assuming exclusive
    /// access to the power controls.
    pub async fn start(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.closed()?;
        enter(h, &mut self.state, State::Starting);
        if self.cfg.power.switched() {
            pins.mosi(false).map_err(pin)?;
        }
        if self.cfg.power.has(Signal::Enable) {
            pins.set(Signal::Enable, true).map_err(pin)?;
        }
        self.activate(pins, h).await
    }
    /// Complete a minimum reset or enable hold after cancellation.
    /// Retry an interrupted shutdown only after this returns. Recovery
    /// also observes this deadline before changing any pin.
    pub async fn settle(&mut self, h: &(impl Sleep + ?Sized)) {
        if let Some(at) = self.until {
            delay(h, at - h.now()).await;
            self.until = None;
        }
    }
    async fn hold(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + ?Sized),
        signal: Signal,
        level: bool,
        duration: Duration,
    ) -> Result<()> {
        // A failed setter may have driven the pad before readback.
        let result = pins.set(signal, level).map_err(pin);
        self.until = Some(h.now() + duration);
        result?;
        self.settle(h).await;
        Ok(())
    }
    async fn activate(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        let t = self.cfg.timeouts;
        let power = self.cfg.power;
        if power.has(Signal::Reset) {
            let first = !power.switched();
            self.hold(pins, h, Signal::Reset, first, t.reset).await?;
            if power != Power::St54Jse {
                self.hold(
                    pins,
                    h,
                    Signal::Reset,
                    !first,
                    if first { t.combo } else { t.ready },
                )
                .await?;
            }
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Request power or pulse reset again. When chip enable is low
    /// the caller must restore it first.
    pub async fn power_on(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Off) {
            return Err(Invalid::State.into());
        }
        self.activate(pins, h).await
    }
    fn release(&self, pins: &mut impl Pins, release: Release) -> Result<()> {
        if self.cfg.power == Power::St54Jse && release == Release::Idle {
            pins.set(Signal::Reset, false).map_err(pin)?;
        }
        Ok(())
    }
    /// Drop the local request. Pulse-operated variants keep reset inactive.
    pub fn power_off(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Diag + ?Sized),
        release: Release,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        self.release(pins, release)?;
        enter(h, &mut self.state, State::Off);
        Ok(())
    }
    /// Set the separate chip enable on parts exposing it.
    pub fn enable(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Diag + ?Sized),
        on: bool,
    ) -> Result<()> {
        self.idle()?;
        self.line(Signal::Enable)?;
        enter(h, &mut self.state, State::Resetting);
        pins.set(Signal::Enable, on).map_err(pin)?;
        enter(
            h,
            &mut self.state,
            if on { State::Ready } else { State::Disabled },
        );
        Ok(())
    }
    /// Low pulse from ST54SPI_CHIP_EN_PULSE_RESET.
    pub async fn pulse_enable(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.idle()?;
        self.line(Signal::Enable)?;
        enter(h, &mut self.state, State::Resetting);
        self.hold(pins, h, Signal::Enable, false, self.cfg.timeouts.enable)
            .await?;
        pins.set(Signal::Enable, true).map_err(pin)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Execute one SPI message. Keep the MOSI pin parked for reads with zero fill.
    pub async fn message<S: Spi + ?Sized>(
        &mut self,
        spi: &mut S,
        pins: &mut impl Connection<S>,
        h: &(impl Sleep + Diag + ?Sized),
        ops: &mut [Transfer<'_>],
    ) -> Result<Counts> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let count = Counts::check(ops, self.cfg.limit)?;
        let switch = self.cfg.power.switched()
            && (count.tx != 0
                || ops
                    .iter()
                    .any(|op| matches!(op,Transfer::Read(_,b) if *b!=0)));
        let controls = pins.controls()?;
        enter(h, &mut self.state, State::Transferring);
        if switch {
            controls.mosi(true).map_err(pin)?;
        }
        let mut result = pins.transfer(spi, h, self.client, ops).await;
        if switch {
            let park = pins.controls().and_then(|p| p.mosi(false).map_err(pin));
            result = if park == Err(crate::Error::Gone) {
                park
            } else {
                result.and(park)
            };
        }
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        result.map(|()| count)
    }
    /// Clock in exactly the requested bytes with MOSI low.
    pub async fn read<S: Spi + ?Sized>(
        &mut self,
        spi: &mut S,
        pins: &mut impl Connection<S>,
        h: &(impl Sleep + Diag + ?Sized),
        dst: &mut [u8],
    ) -> Result<()> {
        self.message(spi, pins, h, &mut [Transfer::Read(dst, 0)])
            .await?;
        Ok(())
    }
    /// Send bytes while routing the output into SPI mode.
    pub async fn write<S: Spi + ?Sized>(
        &mut self,
        spi: &mut S,
        pins: &mut impl Connection<S>,
        h: &(impl Sleep + Diag + ?Sized),
        src: &[u8],
    ) -> Result<()> {
        self.message(spi, pins, h, &mut [Transfer::Write(src)])
            .await?;
        Ok(())
    }
    /// Return pins to a quiescent state. After a cancelled transaction
    /// first ensure the SPI controller has deasserted CS. A chip explicitly
    /// disabled stays disabled until the next start. Complete an
    /// interrupted reset interval with [`Self::settle`] before retrying.
    pub fn stop(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Diag + ?Sized),
        release: Release,
    ) -> Result<()> {
        if self.until.is_some() {
            return Err(Invalid::State.into());
        }
        if self.closed().is_ok() {
            return Ok(());
        }
        enter(h, &mut self.state, State::Stopping);
        if self.cfg.power.switched() {
            pins.mosi(false).map_err(pin)?;
            pins.set(Signal::Reset, true).map_err(pin)?;
        } else if self.cfg.power == Power::St54J {
            pins.set(Signal::Reset, false).map_err(pin)?;
        }
        self.release(pins, release)?;
        self.client = self.cfg.client;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Reinitialize after controller recovery. Quiesce any shared NFC
    /// user first. Externally sequenced devices require external reset.
    pub async fn recover(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        self.settle(h).await;
        self.stop(pins, h, Release::Idle)?;
        self.start(pins, h).await
    }
}
