//! Nested SGPIO edge and emulated level interrupts.
//! linux: max77779_pmic_pinctrl.c, max77779_pmic_sgpio_irqf2cnfg,
//! max77779_sgpio_handle_nested_irq and max77779_sgpio_irq_handler.
use super::{
    Controller, Debounce, Diag, Direction, Fault, I2c, Invalid, Pin, Result, SGPIO_INT, SGPIO_PD,
    SGPIO_PU, Sleep, Trigger, bus,
};
use gpio::Bias;

pub(super) struct Inputs {
    level: u8,
    high: u8,
    changing: u8,
}
impl Inputs {
    pub(super) const NEW: Self = Self {
        level: 0,
        high: 0,
        changing: 0,
    };
    fn commit(&mut self, pin: Pin, direction: Direction) {
        let mask = pin.bit();
        self.changing &= !mask;
        self.level &= !mask;
        self.high &= !mask;
        match direction {
            Direction::Input(_, Some(Trigger::High)) => {
                self.level |= mask;
                self.high |= mask;
            }
            Direction::Input(_, Some(Trigger::Low)) => self.level |= mask,
            _ => {}
        }
    }
    fn active(&self, pin: Pin, value: u8) -> Result<bool> {
        let high = self.high & pin.bit() != 0;
        let trigger = if high { Trigger::High } else { Trigger::Low };
        let expected = Direction::Input(Debounce::Disabled, Some(trigger)).bits()?;
        if value & 0xce != expected {
            return Err(Fault::Mismatch(pin.reg()).into());
        }
        Ok((value & 1 != 0) == high)
    }
}

impl Controller {
    /// Pins requiring a complete configuration after cancellation
    /// or an unconfirmed write.
    pub const fn gpio_incomplete(&self) -> u8 {
        self.inputs.changing
    }

    async fn bias<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        self.c
            .update_reg8(b, h, reg, mask, value)
            .await
            .map_err(bus)?;
        if self.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != value {
            return Err(Fault::Mismatch(reg).into());
        }
        Ok(())
    }

    /// Program mutually exclusive pulls before switching the GPIO mux.
    /// Serialize with IRQ handling. After an interrupted configuration,
    /// retry the same pin before acknowledging or assigning it again.
    /// After reset program all pin settings again before unmasking.
    pub async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
        direction: Direction,
        bias: Bias,
    ) -> Result<()> {
        self.running()?;
        let bits = direction.bits()?;
        let mask = pin.bit();
        let (clear, set) = if bias == Bias::Up {
            (SGPIO_PD, SGPIO_PU)
        } else {
            (SGPIO_PU, SGPIO_PD)
        };
        self.inputs.changing |= mask;
        self.bias(b, h, clear, mask, 0).await?;
        self.bias(b, h, set, mask, if bias == Bias::None { 0 } else { mask })
            .await?;
        self.c
            .write_reg8(b, h, pin.reg(), bits)
            .await
            .map_err(bus)?;
        // A new physical input may already have changed since programming.
        let readback = self.c.read_reg8(b, h, pin.reg()).await.map_err(bus)?;
        let mask = if matches!(direction, Direction::Input(..)) {
            0xfe
        } else {
            0xff
        };
        if readback & mask != bits {
            return Err(Fault::Mismatch(pin.reg()).into());
        }
        self.inputs.commit(pin, direction);
        Ok(())
    }

    pub(super) async fn active_inputs<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mask: u8,
    ) -> Result<u8> {
        let mut active = 0;
        let mut pending = self.inputs.level & mask & !self.inputs.changing;
        while pending != 0 {
            let pin = Pin(pending.trailing_zeros() as u8);
            let value = self.c.read_reg8(b, h, pin.reg()).await.map_err(bus)?;
            if self.inputs.active(pin, value)? {
                active |= pin.bit();
            }
            pending &= !pin.bit();
        }
        Ok(active)
    }

    /// Read nested GPIO causes. A level source may be asserted already
    /// when configured, or while the parent interrupt is masked.
    pub async fn gpio_pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.running()?;
        let pending = self.c.read_reg8(b, h, SGPIO_INT).await.map_err(bus)?;
        Ok(pending | self.active_inputs(b, h, !pending).await?)
    }
    /// After draining the peripheral, clear only handled GPIOs. Keep a
    /// high or low trigger latched until it deasserts. Call [`Self::ack`]
    /// for the parent source, then recheck [`Self::pending`] from the
    /// serialized worker. Bound retries and defer stuck level sources.
    pub async fn gpio_ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        handled: u8,
    ) -> Result<()> {
        self.running()?;
        if self.inputs.changing & handled != 0 {
            return Err(Invalid::Pin.into());
        }
        let cleared = handled & !self.active_inputs(b, h, handled).await?;
        if cleared == 0 {
            return Ok(());
        }
        self.c
            .write_reg8(b, h, SGPIO_INT, cleared)
            .await
            .map_err(bus)
    }
}

#[cfg(kani)]
#[kani::proof]
fn active_level_follows_selected_polarity() {
    let mut inputs = Inputs::NEW;
    let pin = Pin(kani::any::<u8>() & 7);
    let high = kani::any::<bool>();
    let trigger = if high { Trigger::High } else { Trigger::Low };
    let direction = Direction::Input(Debounce::Ms31, Some(trigger));
    let data = kani::any::<bool>();
    inputs.commit(pin, direction);
    let bits = direction.bits().unwrap();
    assert_eq!(bits >> 6, if high { 2 } else { 1 });
    assert_eq!(inputs.level, pin.bit());
    assert_eq!(
        inputs.active(pin, bits | u8::from(data)).unwrap(),
        data == high
    );
    inputs.commit(pin, Direction::Output(data));
    assert_eq!(inputs.level, 0);
}
