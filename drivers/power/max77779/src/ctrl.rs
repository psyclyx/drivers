//! MAX77779 PMIC, nested interrupt sources and SGPIO.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus};
pub mod alarm;
mod sgpio;
use gpio::Trigger;
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{Addr, Client, I2c};

const ID: u8 = 0x00;
const INTSRC_STS: u8 = 0x22;
const INTB_MASK: u8 = 0x24;
const FW_REV: u8 = 0x62;
const SGPIO_INT: u8 = 0xe8;
const SGPIO_PU: u8 = 0xe9;
const SGPIO_PD: u8 = 0xea;
const SGPIO_CNFG0: u8 = 0xed;

/// Top-level interrupt bit positions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// Type C port controller.
    Tcpc,
    /// Fuel gauge.
    Gauge,
    /// Charger.
    Charger,
    /// I²C master.
    Master,
    /// Voltage and current monitor.
    Monitor,
    /// Serial GPIO bank.
    Gpio,
    /// Voltage droop.
    Droop,
    /// PMIC top.
    Top,
}
impl Source {
    /// Mask in INTSRC_STS.
    pub const fn bit(self) -> u8 {
        1 << (self as u8)
    }
}
/// One serial GPIO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin(u8);
impl Pin {
    /// Zero-based pin number.
    pub const fn new(index: u8) -> Option<Self> {
        if index < 8 { Some(Self(index)) } else { None }
    }
    /// Interrupt and pull mask.
    pub const fn bit(self) -> u8 {
        1 << self.0
    }
    fn reg(self) -> u8 {
        SGPIO_CNFG0 + self.0
    }
}
/// SGPIO hardware debounce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Debounce {
    /// No debounce.
    Disabled,
    /// 7 ms.
    Ms7,
    /// 15 ms.
    Ms15,
    /// 31 ms.
    Ms31,
}
/// Serial GPIO direction and data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Physical input with an optional edge or emulated level trigger.
    Input(Debounce, Option<Trigger>),
    /// Push-pull output with initial level.
    Output(bool),
}
impl Direction {
    /// MODE, DBNC_SEL, IRQ_SEL and DATA. Level triggers use the
    /// corresponding edge and software rechecks. GPIO disables VGPI.
    pub fn bits(self) -> Result<u8> {
        Ok(match self {
            Self::Input(d, t) => {
                let irq = match t {
                    None => 0,
                    Some(Trigger::Falling | Trigger::Low) => 1,
                    Some(Trigger::Rising | Trigger::High) => 2,
                    Some(Trigger::Both) => 3,
                };
                4 | ((d as u8) << 4) | (irq << 6)
            }
            Self::Output(level) => 8 | u8::from(level),
        })
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before probe.
    Attached,
    /// Identifying the PMIC.
    Starting,
    /// Interrupts configured.
    Running,
    /// The chip was identified, but its interrupt mask is unconfirmed.
    Masking,
    /// Firmware transaction in progress or requiring cleanup.
    Updating,
    /// Interrupts masked.
    Stopped,
    /// Restart required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Masking => Configured,
        Updating => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Caller-selected PMIC address and active-high interrupt enables.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// PMIC register target.
    pub addr: Addr,
    /// OR of [`Source::bit`] values to unmask.
    pub enabled: u8,
}
/// Identity fields from a successful probe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// PMIC revision.
    pub revision: u8,
    /// OTP revision.
    pub otp: u8,
    /// RISC-V firmware major and minor.
    pub firmware: (u8, u8),
}
/// PMIC main interface.
pub struct Controller {
    pub(crate) c: Client,
    enabled: u8,
    alarm: alarm::Alarm,
    pub(crate) droop: Option<crate::droop::Flight>,
    inputs: sgpio::Inputs,
    pub(crate) state: State,
    pub(crate) service: Option<crate::firmware::Recovery>,
}
impl Controller {
    /// Attach without bus activity.
    pub const fn new(cfg: Config) -> Self {
        Self {
            c: Client::new(cfg.addr),
            enabled: cfg.enabled,
            alarm: alarm::Alarm::Ready,
            droop: None,
            inputs: sgpio::Inputs::NEW,
            state: State::Attached,
            service: None,
        }
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Check the chip before changing the top-level mask. Preserve pending causes.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        if self.service.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let id = self.probe(b, h).await.inspect_err(|_| {
            enter(h, &mut self.state, State::Failed);
        })?;
        self.forward(b, h, self.alarm.enabled(self.enabled)).await?;
        enter(h, &mut self.state, State::Running);
        Ok(id)
    }
    async fn probe<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        let mut id = [0; 3];
        self.c.write_read(b, h, &[ID], &mut id).await.map_err(bus)?;
        if id[0] != 0x79 {
            return Err(Error::Unsupported(Unsupported::Id(id[0])));
        }
        let mut fw = [0; 2];
        self.c
            .write_read(b, h, &[FW_REV], &mut fw)
            .await
            .map_err(bus)?;
        Ok(Detected {
            revision: id[1],
            otp: id[2],
            firmware: (fw[0], fw[1]),
        })
    }
    // Serialize the parent while the hardware and software masks can
    // disagree. Neither a lost write nor a cancelled read publishes a mask.
    async fn forward<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u8,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Masking);
        self.c
            .write_reg8(b, h, INTB_MASK, !enabled)
            .await
            .map_err(bus)?;
        if self.c.read_reg8(b, h, INTB_MASK).await.map_err(bus)? != !enabled {
            return Err(Fault::Mismatch(INTB_MASK).into());
        }
        Ok(())
    }
    fn can_mask(&self) -> Result<()> {
        if matches!(self.state, State::Running | State::Masking) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Select the child interrupts to forward. If interrupted, retry this
    /// full replacement or call [`Self::stop`] before servicing the parent.
    /// linux: max77779_pmic_bus_sync_unlock.
    pub async fn unmask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: u8,
    ) -> Result<()> {
        self.can_mask()?;
        self.forward(b, h, self.alarm.enabled(enabled)).await?;
        self.enabled = enabled;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Read enabled, pending child causes without acknowledging them.
    /// Includes live, software-emulated SGPIO levels. Poll once after
    /// arming or unmasking, then after each parent acknowledgement.
    pub async fn pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.running()?;
        let mut pending = self.c.read_reg8(b, h, INTSRC_STS).await.map_err(bus)?
            & self.alarm.enabled(self.enabled);
        if self.enabled & !pending & Source::Gpio.bit() != 0
            && self.active_inputs(b, h, u8::MAX).await? != 0
        {
            pending |= Source::Gpio.bit();
        }
        Ok(pending)
    }
    /// Acknowledge handled child interrupts only.
    pub async fn ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        handled: u8,
    ) -> Result<()> {
        self.running()?;
        self.c
            .write_reg8(b, h, INTSRC_STS, handled & self.alarm.enabled(self.enabled))
            .await
            .map_err(bus)
    }
    /// Read the physical data bit.
    pub async fn level<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        pin: Pin,
    ) -> Result<bool> {
        self.running()?;
        Ok(self.c.read_reg8(b, h, pin.reg()).await.map_err(bus)? & 1 != 0)
    }
    /// Drive an output without changing the mux.
    pub async fn set<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
        level: bool,
    ) -> Result<()> {
        self.running()?;
        let old = self.c.read_reg8(b, h, pin.reg()).await.map_err(bus)?;
        if old & 0xe != 8 || self.gpio_incomplete() & pin.bit() != 0 {
            return Err(Error::Invalid(Invalid::Pin));
        }
        let value = (old & !1) | u8::from(level);
        self.c
            .write_reg8(b, h, pin.reg(), value)
            .await
            .map_err(bus)?;
        if self.c.read_reg8(b, h, pin.reg()).await.map_err(bus)? != value {
            return Err(Fault::Mismatch(pin.reg()).into());
        }
        Ok(())
    }
    /// Mask forwarding without disturbing child state or the next startup mask.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.can_mask()?;
        self.forward(b, h, 0).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

/// Configured serial GPIO outputs.
impl<B: I2c + ?Sized> gpio::Output<B> for Controller {
    type Pin = Pin;
    type Error = Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
        high: bool,
    ) -> Result<()> {
        self.set(b, h, pin, high).await
    }
}

/// Read the physical level of a configured serial GPIO.
impl<B: I2c + ?Sized> gpio::Input<B> for Controller {
    type Pin = Pin;
    type Error = Error;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
    ) -> Result<bool> {
        self.level(b, h, pin).await
    }
}
