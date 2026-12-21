//! RT6160 probe, power control and register cache management.
//! Linux `rt6160_probe`, `rt6160_enable` and `rt6160_disable`.
use crate::{
    Bank, Error, Fault, Invalid, Result, Settings, Status, Unsupported, Voltage, error::bus, wire,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{Diag, Sleep, lifecycle::enter, time::us};
use i2c::{Addr, Client, I2c};
use regulator::Settle;

/// Power-on timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Minimum interval from asserting EN until I²C is available.
    pub ready: Duration,
}
impl Timeouts {
    /// Linux RT6160_I2CRDY_TIMEUS.
    pub const LINUX: Self = Self { ready: us(100) };
}

/// Caller-supplied electrical choices.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Seven-bit target address.
    pub address: Addr,
    /// The active bank is VSELL when true and VSELH when false.
    pub active_low: bool,
    /// Optional exact ID check. Linux exposes the raw byte.
    pub expected_id: Option<u8>,
    /// Optional settings to install at initial power-up. By default
    /// inherit the hardware settings and preserve them on restart.
    pub initial: Option<Settings>,
    /// Start-up timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// Preserve existing settings on first use.
    #[must_use]
    pub const fn new(address: Addr, active_low: bool) -> Self {
        Self {
            address,
            active_low,
            expected_id: None,
            initial: None,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Hardware identity read on start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Raw DEVID value.
    pub id: u8,
}

/// Lifecycle of the regulator and its cached image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No transactions yet.
    Attached,
    /// Access may be partially complete. Restart after cancellation.
    Configuring,
    /// The cached settings agree with the regulator.
    Enabled,
    /// Hardware is unavailable. Cache is retained for restart.
    Stopped,
    /// An update failed or a GPIO level is uncertain.
    Failed,
    /// The host I²C adapter was removed.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Configuring=>Handoff,Enabled=>Running,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// One converter with an independently owned bus.
pub struct Controller {
    cfg: Config,
    client: Client,
    state: State,
    desired: Option<Settings>,
    detected: Option<Detected>,
    settle: Settle,
}
impl Controller {
    /// Validate configuration without accessing the device or GPIOs.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        Ok(Self {
            cfg,
            client: Client::new(cfg.address),
            state: State::Attached,
            desired: cfg.initial,
            detected: None,
            settle: Settle::new(),
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last successfully identified part.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Last committed settings or pending off-line configuration.
    #[must_use]
    pub const fn settings(&self) -> Option<Settings> {
        self.desired
    }
    /// Stage settings without I²C access while EN is low.
    pub fn configure(&mut self, settings: Settings) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {
                self.desired = Some(settings);
                Ok(())
            }
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    fn running(&self) -> Result<Settings> {
        match (self.state, self.desired) {
            (State::Enabled, Some(v)) => Ok(v),
            (State::Gone, _) => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if error == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        error
    }

    /// Probe after external power-on. Reapply the desired settings
    /// across power loss or a cancelled update, checking each write.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.state, State::Configuring);
        // stop() can leave EN high. The selector may already read its
        // target while the physical rail is still slewing. Wait for both
        // that transition and the I²C power-on interval before recovery.
        self.settle.arm(self.cfg.timeouts.ready);
        self.settle.finish(h).await;
        let id = self
            .client
            .read_reg8(b, h, wire::DEVID)
            .await
            .map_err(|e| self.fail(h, bus(e)))?;
        if self.cfg.expected_id.is_some_and(|expected| id != expected) {
            return Err(self.fail(h, Unsupported::Identity(id).into()));
        }
        self.commit(b, h, self.desired).await?;
        let d = Detected { id };
        self.detected = Some(d);
        Ok(d)
    }

    /// Drive logical EN high and start. If probing fails, EN remains
    /// asserted so the caller can recover or explicitly disable.
    pub async fn enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gpio: &mut G,
        en: Line<G::Pin>,
    ) -> Result<Detected> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.settle.finish(h).await;
        en.write(gpio, true)
            .map_err(|_| self.fail(h, Fault::Gpio.into()))?;
        self.start(b, h).await
    }

    async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        settings: Option<Settings>,
    ) -> Result<Settings> {
        let low = self.cfg.active_low;
        let control = self.client.read_reg8(b, h, wire::CNTL).await.map_err(bus)?;
        let suspend = self
            .client
            .read_reg8(b, h, Bank::Suspend.register(low))
            .await
            .map_err(bus)?;
        let active = self
            .client
            .read_reg8(b, h, Bank::Active.register(low))
            .await
            .map_err(bus)?;
        let current = Settings::decode(control, active, suspend);
        let Some(next) = settings else {
            return Ok(current);
        };
        for ((address, mask, bits), old) in
            next.fields(low).into_iter().zip([control, suspend, active])
        {
            if old & mask == bits {
                continue;
            }
            // CNTL is verified first. The host holds VSEL constant,
            // so at most one of these independent banks drives the rail.
            if address != wire::CNTL {
                self.settle
                    .arm(next.ramp.delay(Voltage::decode(old), Voltage::decode(bits)));
            }
            self.client
                .write_reg8(b, h, address, (old & !mask) | bits)
                .await
                .map_err(bus)?;
            if self.client.read_reg8(b, h, address).await.map_err(bus)? & mask != bits {
                return Err(Fault::Verify(address).into());
            }
        }
        self.settle.finish(h).await;
        Ok(next)
    }

    async fn commit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        settings: Option<Settings>,
    ) -> Result<()> {
        let next = self
            .update(b, h, settings)
            .await
            .map_err(|e| self.fail(h, e))?;
        self.desired = Some(next);
        enter(h, &mut self.state, State::Enabled);
        Ok(())
    }

    /// Change the mode, slew rate and both voltages. A failed update
    /// leaves the previous cache intact. Call `start` to restore it.
    pub async fn apply<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        settings: Settings,
    ) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Configuring);
        self.commit(b, h, Some(settings)).await
    }

    /// Change the selected bank's programmed voltage.
    pub async fn set_voltage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bank: Bank,
        v: Voltage,
    ) -> Result<()> {
        let mut next = self.running()?;
        match bank {
            Bank::Active => next.active = v,
            Bank::Suspend => next.suspend = v,
        }
        self.apply(b, h, next).await
    }

    /// Drive the physical VSEL GPIO and wait for the larger possible
    /// voltage transition. The active level is determined by `Config`.
    pub async fn select<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        gpio: &mut G,
        h: &H,
        pin: G::Pin,
        bank: Bank,
    ) -> Result<()> {
        let settings = self.running()?;
        enter(h, &mut self.state, State::Configuring);
        self.settle
            .arm(settings.ramp.delay(settings.active, settings.suspend));
        gpio.set(pin, bank.register(self.cfg.active_low) == wire::VSELH)
            .map_err(|_| self.fail(h, Fault::Gpio.into()))?;
        self.settle.finish(h).await;
        enter(h, &mut self.state, State::Enabled);
        Ok(())
    }

    /// Read fault indications. Status is never cached.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.running()?;
        self.client
            .read_reg8(b, h, wire::STATUS)
            .await
            .map(Status::decode)
            .map_err(|e| self.fail(h, bus(e)))
    }

    /// Retain the cache and cease bus access before externally managed
    /// power-down. This call leaves EN unchanged and preserves any
    /// pending ramp for the next start.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
    }

    /// Deassert the logical EN signal. This can also release a GPIO
    /// independent of a removed I²C adapter. Shutdown is immediate
    /// even during a ramp. A subsequent enable waits before driving EN.
    pub fn disable<G: Gpio + ?Sized, H: Diag + ?Sized>(
        &mut self,
        gpio: &mut G,
        h: &H,
        en: Line<G::Pin>,
    ) -> Result<()> {
        self.stop(h);
        en.write(gpio, false).map_err(|_| {
            if self.state != State::Gone {
                enter(h, &mut self.state, State::Failed);
            }
            Fault::Gpio.into()
        })
    }
}
