//! Local and remotely controlled PMIC GPIOs.
use crate::{Chip, Controller, Error, Invalid, Result, bank::GPIO};
use crate::{ctrl::field, error::bus};
use gpio::Bias;
use hw::{Diag, Sleep};
use i2c::I2c;
const OUT: u8 = 1 << 5;
const OE: u8 = 1 << 6;
/// GPIO configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    /// Mutually exclusive pull selection.
    pub bias: Bias,
    /// Select 4 mA drive instead of 2 mA.
    pub strong: bool,
    /// Output latch level or None for input.
    pub output: Option<bool>,
    /// Two-bit remote GPIO mode, zero for local.
    pub remote: u8,
}

impl Pin {
    /// Pack the writable fields of GPIOx_SET.
    pub const fn bits(self) -> Option<u8> {
        if self.remote > 3 {
            return None;
        }
        let pull = match self.bias {
            Bias::None => 0,
            Bias::Down => 8,
            Bias::Up => 16,
        };
        let out = match self.output {
            Some(true) => OE | OUT,
            Some(false) => OE,
            None => 0,
        };
        Some(self.remote | ((self.strong as u8) << 2) | pull | out)
    }
}
impl Chip {
    /// Number of GPIOs.
    pub const fn pins(self) -> u8 {
        if self.main() { 6 } else { 10 }
    }
    fn control(self, index: u8) -> Result<u8> {
        if index >= self.pins() {
            return Err(Error::Invalid(Invalid::Pin));
        }
        Ok(if self.main() { 5 } else { 8 } + index)
    }
}
impl Controller {
    /// Apply pull, drive, direction and initial output in one update.
    pub async fn pin<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        cfg: Pin,
    ) -> Result<()> {
        self.running()?;
        let reg = self.chip().control(index)?;
        let bits = cfg.bits().ok_or(Error::Invalid(Invalid::Pin))?;
        field(b, h, GPIO, reg, 0x7f, bits).await
    }
    /// Read the output latch for an output, or STATUS for an input.
    pub async fn get<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        index: u8,
    ) -> Result<bool> {
        self.running()?;
        let reg = self.chip().control(index)?;
        let ctrl = GPIO.read_reg8(b, h, reg).await.map_err(bus)?;
        if ctrl & OE != 0 {
            return Ok(ctrl & OUT != 0);
        }
        let status = if self.chip().main() { 4 } else { 6 };
        Ok(GPIO
            .read_reg8(b, h, status + index / 8)
            .await
            .map_err(bus)?
            & (1 << (index % 8))
            != 0)
    }
    /// Update a local output. Reject inputs and remote control.
    pub async fn set<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        high: bool,
    ) -> Result<()> {
        self.running()?;
        let reg = self.chip().control(index)?;
        let ctrl = GPIO.read_reg8(b, h, reg).await.map_err(bus)?;
        if ctrl & (OE | 3) != OE {
            return Err(Error::Invalid(Invalid::Pin));
        }
        field(b, h, GPIO, reg, OUT, u8::from(high) << 5).await
    }
    /// Read the complete GPIO interrupt bank in register order.
    pub async fn pin_events<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        self.running()?;
        let len = if self.chip().main() { 2 } else { 3 };
        let mut bytes = [0; 4];
        GPIO.write_read(b, h, &[0], &mut bytes[..len])
            .await
            .map_err(bus)?;
        Ok(u32::from_le_bytes(bytes))
    }
    /// Apply raw GPIO interrupt masks. One suppresses an event. The
    /// caller retains ownership of these masks across PMIC handoff.
    pub async fn pin_masks<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: u32,
    ) -> Result<()> {
        self.running()?;
        let len = if self.chip().main() { 2 } else { 3 };
        if mask >> (len * 8) != 0 {
            return Err(Error::Invalid(Invalid::Mask));
        }
        let [a, b1, c, _] = mask.to_le_bytes();
        GPIO.send(b, h, &[len as u8, a, b1, c][..=len])
            .await
            .map_err(bus)
    }
}

// The caller configures the pin and lends the bus for the duration of
// the worker. A local output uses its readable latch for confirmation.
impl<B: I2c + ?Sized> gpio::Input<B> for Controller {
    type Pin = u8;
    type Error = Error;
    async fn sense<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H, pin: u8) -> Result<bool> {
        self.get(b, h, pin).await
    }
}
impl<B: I2c + ?Sized> gpio::Output<B> for Controller {
    type Pin = u8;
    type Error = Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: u8,
        high: bool,
    ) -> Result<()> {
        self.set(b, h, pin, high).await
    }
}
