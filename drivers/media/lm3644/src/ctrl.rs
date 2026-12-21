//! Standby, trigger and fault handling per TI SNVSA52E, sections
//! 8.4.5, 8.5.1 and 8.6. Only the final ENABLE write can arm an output.
use crate::{
    Error, Fault, Flags, Invalid, Limits, Plan, Request, Result, Settings, Strobe, Variant, Wait,
    error::bus, wire,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};
use i2c::{Addr, Client, I2c};

/// Explicit current and duration limits plus static converter settings.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Seven-bit target address.
    pub address: Addr,
    /// Required limits supplied by the caller.
    pub limits: Limits,
    /// Voltage monitoring, boost, temperature and TX selection.
    pub settings: Settings,
}
impl Config {
    /// Start from the static register defaults. TX fallback is disabled
    /// until its currents are supplied explicitly.
    #[must_use]
    pub fn new(address: Addr, limits: Limits) -> Self {
        Self {
            address,
            limits,
            settings: Settings::default(),
        }
    }
}

/// Output state as seen by the serialized owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed.
    Attached,
    /// Setup or output change in progress, disarm after cancellation.
    Programming,
    /// Output disabled and static configuration verified.
    Standby,
    /// Software torch on.
    Torch,
    /// Hardware timer running for a software-triggered flash.
    Flash,
    /// An external flash or torch command can activate the output.
    Armed,
    /// Disarmed and no further commands until start.
    Stopped,
    /// Recover by starting again after checking diagnostic flags.
    Failed,
    /// Adapter removed. HWEN can still be deasserted independently.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Programming=>Handoff,Standby=>Configured,Torch=>Running,Flash=>Running,
        Armed=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// Status sampled from the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// ENABLE value observed before any corrective action.
    pub enable: u8,
    /// Newly read diagnostic bits.
    pub flags: Flags,
    /// Raw seven-bit IVFM current scale.
    pub last_flash: u8,
}

/// Driver state without a bus or GPIO borrow.
pub struct Controller {
    cfg: Config,
    client: Client,
    state: State,
    variant: Option<Variant>,
    pending: Flags,
}
impl Controller {
    /// Validate static fields without touching hardware.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        cfg.settings.fields()?;
        Ok(Self {
            cfg,
            client: Client::new(cfg.address),
            state: State::Attached,
            variant: None,
            pending: Flags::NONE,
        })
    }
    /// Current output state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recently identified device.
    #[must_use]
    pub const fn detected(&self) -> Option<Variant> {
        self.variant
    }
    /// All flags read since the last call, including samples taken on
    /// probe, standby entry and partially successful status transfers.
    pub fn take_flags(&mut self) -> Flags {
        core::mem::take(&mut self.pending)
    }

    fn known(&self) -> Result<Variant> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.variant.ok_or_else(|| Invalid::State.into())
    }
    // linux: lwis/lwis_i2c.c i2c_read, perform_read_transfer.
    // Use one transaction for the byte address and repeated-start read.
    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<u8> {
        self.client.read_reg8(b, h, reg).await.map_err(bus)
    }
    async fn checked<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: u8,
        mask: u8,
    ) -> Result<()> {
        self.client
            .write_reg8(b, h, reg, value)
            .await
            .map_err(bus)?;
        if self.read(b, h, reg).await? & mask != value & mask {
            return Err(Fault::Verify(reg).into());
        }
        Ok(())
    }
    async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        fields: &[(u8, u8, u8)],
    ) -> Result<()> {
        for &(reg, mask, bits) in fields {
            let old = self.read(b, h, reg).await?;
            if old & mask != bits {
                self.checked(b, h, reg, (old & !mask) | bits, mask).await?;
            }
        }
        Ok(())
    }
    async fn standby<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.checked(b, h, wire::ENABLE, 0, 0xff).await
    }
    async fn flags<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Flags> {
        let lo = self.read(b, h, wire::FLAGS[0]).await?;
        self.pending |= Flags::decode(lo, 0);
        let hi = self.read(b, h, wire::FLAGS[1]).await?;
        let flags = Flags::decode(lo, hi);
        self.pending |= flags;
        Ok(flags)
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
    // A failed write may still have asserted an enable. If the adapter
    // is present, prioritize any error turning the converter back off.
    async fn disarm_error<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mut error: Error,
    ) -> Error {
        if error != Error::Gone
            && let Err(e) = self.standby(b, h).await
        {
            error = e;
        }
        self.fail(h, error)
    }
    async fn check_faults<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let flags = self.flags(b, h).await?;
        if !flags.faults().is_empty() {
            return Err(Fault::Latched(flags.0).into());
        }
        Ok(())
    }

    /// Detect the exact revision and enter standby before configuring
    /// any fields. First report a latched hardware fault to the caller.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Variant> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        // Disarm a previously identified output before a recovery probe.
        if self.variant.is_some() && self.state != State::Stopped {
            enter(h, &mut self.state, State::Programming);
            self.standby(b, h).await.map_err(|e| self.fail(h, e))?;
        }
        enter(h, &mut self.state, State::Programming);
        self.variant = None;
        let id = self
            .read(b, h, wire::ID)
            .await
            .map_err(|e| self.fail(h, e))?;
        let part = Variant::detect(id).map_err(|e| self.fail(h, e.into()))?;
        self.variant = Some(part);
        self.standby(b, h).await.map_err(|e| self.fail(h, e))?;
        self.check_faults(b, h).await.map_err(|e| self.fail(h, e))?;
        self.program(b, h, &self.cfg.settings.fields()?)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Standby);
        Ok(part)
    }

    /// Assert HWEN, allow the caller's supply interval and start. If
    /// startup fails, try to release HWEN before returning the error.
    pub async fn power_on<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        en: Line<G::Pin>,
        settle: Duration,
    ) -> Result<Variant> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        en.write(g, true)
            .map_err(|_| self.fail(h, Fault::Gpio.into()))?;
        enter(h, &mut self.state, State::Programming);
        delay(h, settle).await;
        match self.start(b, h).await {
            Ok(v) => Ok(v),
            Err(e) => {
                self.cut_power(h, g, en)?;
                Err(e)
            }
        }
    }

    /// Immediately release HWEN, even if the I²C adapter has vanished.
    /// Further use requires an explicit power-on and probe.
    pub fn cut_power<G: Gpio + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        g: &mut G,
        en: Line<G::Pin>,
    ) -> Result<()> {
        if en.write(g, false).is_err() {
            if self.state != State::Gone {
                enter(h, &mut self.state, State::Failed);
            }
            return Err(Fault::Gpio.into());
        }
        self.variant = None;
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }

    async fn emit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: Plan,
    ) -> Result<()> {
        self.check_faults(b, h).await?;
        self.program(b, h, &p.fields()).await?;
        self.checked(b, h, wire::ENABLE, p.enable, 0xff).await
    }

    /// Start a torch, trigger a flash or arm an external source.
    /// Call only in standby. A rejected request produces no bus traffic.
    /// linux: drivers/media/i2c/lm3646.c lm3646_set_ctrl also requires
    /// standby before flash strobe. Chip-specific codes follow SNVSA52E.
    pub async fn apply<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        request: Request,
    ) -> Result<Plan> {
        let part = self.known()?;
        if self.state != State::Standby {
            return Err(Invalid::State.into());
        }
        let plan = Plan::new(part, self.cfg.settings, self.cfg.limits, request)?;
        enter(h, &mut self.state, State::Programming);
        if let Err(e) = self.emit(b, h, plan).await {
            return Err(self.disarm_error(b, h, e).await);
        }
        let state = match request {
            Request::Torch {
                external: false, ..
            } => State::Torch,
            Request::Flash {
                strobe: Strobe::Software,
                ..
            } => State::Flash,
            _ => State::Armed,
        };
        enter(h, &mut self.state, state);
        Ok(plan)
    }

    async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Report> {
        let enable = self.read(b, h, wire::ENABLE).await?;
        let flags = self.flags(b, h).await?;
        let last_flash = self.read(b, h, wire::LAST_FLASH).await? & 0x7f;
        Ok(Report {
            enable,
            flags,
            last_flash,
        })
    }

    /// Read both flag bytes and the last flash level. Faults disarm the
    /// output. External trigger sources remain armed on normal timeout.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Report> {
        self.known()?;
        if matches!(self.state, State::Stopped | State::Programming) {
            return Err(Invalid::State.into());
        }
        let report = match self.sample(b, h).await {
            Ok(r) => r,
            Err(e) => return Err(self.disarm_error(b, h, e).await),
        };
        let fault = !report.flags.faults().is_empty();
        let complete = matches!(self.state, State::Flash | State::Torch)
            && report.enable & wire::FLASH_MODE == 0
            || self.state == State::Flash && report.flags.contains(Flags::TIMEOUT);
        if fault || complete {
            enter(h, &mut self.state, State::Programming);
            self.standby(b, h).await.map_err(|e| self.fail(h, e))?;
            enter(
                h,
                &mut self.state,
                if fault { State::Failed } else { State::Standby },
            );
        }
        Ok(report)
    }

    /// Wait for a software-triggered pulse. The bound includes bus
    /// overhead. On watchdog expiry, explicitly turn off both channels.
    pub async fn wait_flash<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<Report> {
        self.known()?;
        if self.state != State::Flash {
            return Err(Invalid::State.into());
        }
        let mut poll = Paced::start(h, Wait::Flash, bound);
        loop {
            let enable = match self.read(b, h, wire::ENABLE).await {
                Ok(e) => e,
                Err(e) => return Err(self.disarm_error(b, h, e).await),
            };
            if enable & wire::FLASH_MODE != wire::FLASH_MODE {
                let report = self.status(b, h).await?;
                if !report.flags.faults().is_empty() {
                    return Err(Fault::Latched(report.flags.0).into());
                }
                if !report.flags.contains(Flags::TIMEOUT) {
                    return Err(self.disarm_error(b, h, Fault::Interrupted.into()).await);
                }
                return Ok(poll.ready(report));
            }
            if let Err(e) = poll.not_yet(enable).await {
                self.off(b, h).await?;
                return Err(e.into());
            }
        }
    }

    /// Disarm both sources, verify standby and preserve all new flags.
    /// A failed or interrupted setup requires `start` before reuse.
    pub async fn off<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Flags> {
        self.known()?;
        if self.state == State::Stopped {
            return Err(Invalid::State.into());
        }
        let recover = matches!(self.state, State::Programming | State::Failed);
        enter(h, &mut self.state, State::Programming);
        self.standby(b, h).await.map_err(|e| self.fail(h, e))?;
        let flags = self.flags(b, h).await.map_err(|e| self.fail(h, e))?;
        let next = if recover || !flags.faults().is_empty() {
            State::Failed
        } else {
            State::Standby
        };
        enter(h, &mut self.state, next);
        Ok(flags)
    }

    /// Cease emitting and return bus ownership. Leave HWEN to the caller.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.variant.is_some() && self.state != State::Stopped {
            self.off(b, h).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
