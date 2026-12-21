//! One-wire mode selection, power sequencing and I²C profile control.
use crate::{
    Boost, Error, Fault, Invalid, Mode, Profile, Result, Unsupported,
    error::{bus, gpio},
    wire,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
};
use i2c::{Addr, Client, I2c};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Programming OWI.
    Reset,
    /// Power on and settled.
    Ready,
    /// Verifying the scene.
    Configuring,
    /// Scene active.
    Running,
    /// Amplifier disabled.
    Stopped,
    /// Reinitialization required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Ready => Handoff,
        Configuring => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// OWI and startup timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// OWI reset hold.
    pub reset: Duration,
    /// High and low pulse durations.
    pub half: Duration,
    /// Gap that invalidates a mode write.
    pub max_gap: Duration,
    /// Delay between mode attempts.
    pub retry: Duration,
    /// Settling after power-up.
    pub up: Duration,
    /// Hold after power-down.
    pub down: Duration,
    /// Settling before scene and filter writes.
    pub filter: Duration,
}

impl Timeouts {
    /// linux: sia81xx_owi_init, sia81xx_resume, sia81xx_suspend, sia81xx_reg_init.
    pub const LINUX: Self = Self {
        reset: ms(1),
        half: us(1),
        max_gap: us(160),
        retry: ms(1),
        up: ms(45),
        down: ms(1),
        filter: us(10),
    };
}
/// Mode programming retry budget.
#[derive(Clone, Copy, Debug)]
pub struct Retries {
    /// Total attempts including the initial one.
    pub attempts: u8,
}
impl Retries {
    /// linux: MAX_OWI_RETRY_TIMES.
    pub const LINUX: Self = Self { attempts: 10 };
}
/// Electrical controls supplied per device.
#[derive(Clone, Copy, Debug)]
pub struct Pins<P> {
    /// OWI output. Asserted means high on the amplifier input.
    pub owi: Line<P>,
    /// Separate chip enable when present. Omit if shared with OWI.
    pub enable: Option<Line<P>>,
}
/// Bus client and timing policy.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// I²C slave address.
    pub addr: Addr,
    /// Enable excursion filtering after writing the scene.
    pub xfilter: bool,
    /// Timing policy.
    pub timeouts: Timeouts,
    /// Retry budget.
    pub retries: Retries,
}
impl Config {
    /// Linux timing defaults.
    pub const fn new(addr: Addr, xfilter: bool) -> Self {
        Self {
            addr,
            xfilter,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// State of one SIA8109.
pub struct Controller {
    cfg: Config,
    state: State,
    profile: Option<Profile>,
}
impl Controller {
    /// Validate parameters without I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        let t = cfg.timeouts;
        if cfg.addr.is_ten_bit()
            || cfg.retries.attempts == 0
            || t.half < us(1)
            || t.half >= t.max_gap
            || t.max_gap > us(160)
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            profile: None,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last completely verified profile in the current run.
    pub const fn profile(&self) -> Option<Profile> {
        if matches!(self.state, State::Running) {
            self.profile
        } else {
            None
        }
    }
    /// Power up and program an OWI mode. No I²C adapter is borrowed.
    /// linux: sia81xx_owi_write_mode, sia81xx_resume.
    pub async fn power_up<
        G: Gpio<Error: hw::error::BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        g: &mut G,
        h: &H,
        pins: Pins<G::Pin>,
        mode: Mode,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let r = self.power(g, h, pins, mode).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        r
    }
    async fn power<G: Gpio<Error: hw::error::BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        g: &mut G,
        h: &H,
        pins: Pins<G::Pin>,
        mode: Mode,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        if let Some(en) = pins.enable {
            en.write(g, false).map_err(gpio)?;
        }
        for attempt in 0..self.cfg.retries.attempts {
            if attempt != 0 {
                hw::wait::delay(h, t.retry).await;
            }
            pins.owi.write(g, false).map_err(gpio)?;
            hw::wait::delay(h, t.reset).await;
            // linux: __sia81xx_owi_write_mode. The last pulse stays high.
            let mut previous = hw::Instant::ZERO;
            let mut late = false;
            for edge in 0..mode.edges() {
                if edge != 0 {
                    hw::wait::delay(h, t.half).await;
                }
                // The physical edge can occur anywhere inside the GPIO
                // operation. Bound from before the previous drive to after
                // this one, including any posted-write readback on either.
                let before = h.now();
                pins.owi.write(g, edge % 2 == 0).map_err(gpio)?;
                let now = h.now();
                if edge != 0 && now.since(previous) >= t.max_gap {
                    late = true;
                    break;
                }
                previous = before;
            }
            if !late {
                if let Some(en) = pins.enable {
                    en.write(g, true).map_err(gpio)?;
                }
                hw::wait::delay(h, t.up).await;
                return Ok(());
            }
            pins.owi.write(g, false).map_err(gpio)?;
        }
        Err(Error::Device(Fault::Timing))
    }
    /// Check identity and apply a scene after the part settles. Also
    /// usable when another controller drives the OWI and enable lines.
    pub async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        scene: impl Into<Profile>,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Configuring);
        let profile = scene.into();
        let r = self.program(b, h, profile).await;
        self.profile = r.as_ref().ok().map(|()| profile);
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
    // linux: sia81xx_reg_init, sia8109_set_xfilter.
    async fn identify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let id = Client::new(self.cfg.addr)
            .read_reg8(b, h, wire::CHIP_ID)
            .await
            .map_err(bus)?;
        match id {
            wire::V0_1 => Ok(()),
            u8::MAX => Err(Error::Gone),
            _ => Err(Error::Unsupported(Unsupported::Id(id))),
        }
    }
    async fn readback<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        profile: Profile,
    ) -> Result<()> {
        let mut actual = [0; 14];
        Client::new(self.cfg.addr)
            .write_read(b, h, &[wire::SYSCTRL], &mut actual)
            .await
            .map_err(bus)?;
        if let Some(reg) = profile.mismatch(self.cfg.xfilter, &actual) {
            return Err(Error::Device(Fault::Readback(reg)));
        }
        Ok(())
    }
    async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        profile: Profile,
    ) -> Result<()> {
        self.identify(b, h).await?;
        let c = Client::new(self.cfg.addr);
        hw::wait::delay(h, self.cfg.timeouts.filter).await;
        c.send(b, h, &profile.message()).await.map_err(bus)?;
        hw::wait::delay(h, self.cfg.timeouts.filter).await;
        if self.cfg.xfilter {
            c.write_reg8(b, h, wire::EXCUR_CTRL_2, wire::XFILTER)
                .await
                .map_err(bus)?;
        }
        self.readback(b, h, profile).await
    }
    /// Confirm identity and all register settings after an external
    /// power event. No register writes. Stop and restart on failure.
    pub async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let profile = self.profile().ok_or(Error::Invalid(Invalid::State))?;
        let r = async {
            self.identify(b, h).await?;
            self.readback(b, h, profile).await
        }
        .await;
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Combined GPIO and register startup. Disables on error. A
    /// cancellation still requires the caller to run `stop`. Pass a
    /// [`crate::Scene`] for its default boost or use [`crate::Scene::with_boost`]
    /// to apply a selected level in the initial burst.
    pub async fn start<
        G: Gpio<Error: hw::error::BusError> + ?Sized,
        B: I2c + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &H,
        pins: Pins<G::Pin>,
        mode: Mode,
        scene: impl Into<Profile>,
    ) -> Result<()> {
        let r = match self.power_up(g, h, pins, mode).await {
            Ok(()) => self.configure(b, h, scene).await,
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => Err(e),
        };
        if r.is_err() {
            self.disable(g, h, pins).await?;
        }
        r
    }
    /// Read the current boost selector.
    pub async fn boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Boost> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let code = Client::new(self.cfg.addr)
            .read_reg8(b, h, wire::BOOST_CFG)
            .await
            .map_err(bus)?;
        Boost::decode(code).ok_or(Error::Device(Fault::Boost(code)))
    }
    /// Change and read back the boost setting. Mute first.
    /// linux: sia81xx_volme_boost_set.
    pub async fn set_boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        boost: Boost,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Configuring);
        let c = Client::new(self.cfg.addr);
        let r = async {
            c.write_reg8(b, h, wire::BOOST_CFG, boost as u8)
                .await
                .map_err(bus)?;
            let actual = c.read_reg8(b, h, wire::BOOST_CFG).await.map_err(bus)?;
            if actual != boost as u8 {
                return Err(Error::Device(Fault::Readback(wire::BOOST_CFG)));
            }
            if let Some(profile) = &mut self.profile {
                profile.boost = boost;
            }
            Ok(())
        }
        .await;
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
    async fn disable<G: Gpio<Error: hw::error::BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        g: &mut G,
        h: &H,
        pins: Pins<G::Pin>,
    ) -> Result<()> {
        pins.enable
            .unwrap_or(pins.owi)
            .write(g, false)
            .map_err(gpio)?;
        hw::wait::delay(h, self.cfg.timeouts.down).await;
        Ok(())
    }
    /// Power off via the enable line. linux: sia81xx_suspend.
    pub async fn stop<G: Gpio<Error: hw::error::BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        pins: Pins<G::Pin>,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let r = self.disable(g, h, pins).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        r
    }
    /// Record a shutdown performed by an external reset controller.
    pub fn detach(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Stopped);
    }
}
