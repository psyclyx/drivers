//! Physical GPIO and sequencer access. Linux `pinctrl-slg51002.c`,
//! `slg51002_gpio_direction_output` and `slg51002_gpio_seq_set`.
use crate::{
    Controller, Invalid, Mode, Patch, Result, Revision, Unsupported,
    regs::{GPIO_DIR, IO_GPIO_STATUS, IO_GPIO1_CONF},
    wire::Route,
};
use hw::{Diag, Sleep};
use i2c::I2c;

/// Physical pin direction. Sequence controls are output-only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Sample a physical pin.
    Input,
    /// Drive a pad or matrix signal.
    Output,
}

/// Level from the input register or the output latch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinState {
    /// Configured direction.
    pub direction: Direction,
    /// Physical input sample or programmed output.
    pub high: bool,
}

impl Controller {
    fn line(&self, index: u8) -> Result<Route> {
        self.ready()?;
        self.cfg
            .mode
            .route(index)
            .ok_or_else(|| Invalid::Pin(index).into())
    }

    fn output(&self, route: Route, high: bool) -> Patch {
        // GPIO mode selects one of the constant mux inputs, 0 or 1.
        // Control mode uses bit 0 alone as an external switch.
        let mask = if self.cfg.mode == Mode::LdoGpio {
            0x3f
        } else {
            route.mask
        };
        Patch::new(route.register, mask, if high { route.mask } else { 0 })
    }

    /// Configure a physical input or output, or select an initial
    /// sequence output. The output latch is written before direction.
    pub async fn configure_pin<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        line: u8,
        state: PinState,
    ) -> Result<()> {
        let route = self.line(line)?;
        let Some(pad) = route.pad else {
            if state.direction == Direction::Input {
                return Err(Unsupported::Input(line).into());
            }
            return self.set_pin(b, h, line, state.high).await;
        };
        let address = IO_GPIO1_CONF + u16::from(pad);
        match state.direction {
            Direction::Input => {
                self.update(b, h, &[Patch::new(address, GPIO_DIR, 0)], true)
                    .await
            }
            Direction::Output => {
                let ops = [
                    self.output(route, state.high),
                    Patch::new(address, GPIO_DIR, GPIO_DIR),
                ];
                self.update(b, h, &ops, true).await
            }
        }
    }

    /// Set a previously configured output, switch or sequence trigger.
    pub async fn set_pin<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        line: u8,
        high: bool,
    ) -> Result<()> {
        let route = self.line(line)?;
        let protected = self.cfg.mode.has_switches() && self.ready()?.revision != Revision::Ab;
        self.update(b, h, &[self.output(route, high)], protected)
            .await
    }

    /// Read the pad sample for an input or the control bit for an output.
    pub async fn pin<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        line: u8,
    ) -> Result<PinState> {
        let route = self.line(line)?;
        if let Some(pad) = route.pad
            && self.byte(b, h, IO_GPIO1_CONF + u16::from(pad)).await? & GPIO_DIR == 0
        {
            let high = self.byte(b, h, IO_GPIO_STATUS).await? & (1 << pad) != 0;
            return Ok(PinState {
                direction: Direction::Input,
                high,
            });
        }
        let high = self.byte(b, h, route.register).await? & route.mask != 0;
        Ok(PinState {
            direction: Direction::Output,
            high,
        })
    }
}
