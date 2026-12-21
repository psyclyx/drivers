//! ST21 reset and IRQ-pin recovery.
//!
//! Mask and detach the IRQ before driving its pin. Keep it detached
//! after an interruption. Call [`Controller::release_irq`] with the
//! same lines before returning the pad to the interrupt controller.
//! Reapply interrupt mux, trigger and bias after changing direction.
//!
//! linux: st21nfc_dev_ioctl ST21NFC_RECOVERY, ST21NFC_PULSE_RESET.
use crate::{Controller, Error, Invalid, Result, State, error::gpio, wire::Power};
use gpio::{Direction, Gpio, Line};
use hw::{Diag, Sleep, error::BusError, lifecycle::enter, wait::delay};
use nfc::{Endpoint, Package};

/// Reset and data-ready signals. Reset is logically true when asserted.
/// IRQ is logically true at the active data-ready level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lines<P> {
    /// Hardware reset output.
    pub reset: Line<P>,
    /// Bidirectional IRQ during recovery.
    pub data: Line<P>,
}
impl Controller {
    /// A frame or a pin sequence may have been partially transferred.
    /// Recover the adapter, release any driven IRQ and reset the chip.
    pub const fn must_reset(&self) -> bool {
        self.partial || self.irq_driven || self.transaction
    }
    /// A cancelled or failed recovery may still be driving IRQ.
    pub const fn irq_driven(&self) -> bool {
        self.irq_driven
    }
    /// Return the recovery pad to input without touching the reset line.
    /// A failed release retains the obligation.
    pub fn release_irq<G: Direction<Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        lines: Lines<G::Pin>,
    ) -> Result<()> {
        if self.irq_driven {
            lines.data.set_direction(g, None).map_err(gpio)?;
            self.irq_driven = false;
            // Returning a pad to input does not complete an interrupted
            // recovery. Only the full waveform or a fresh reset can.
            self.partial = true;
        }
        Ok(())
    }
    /// Normal reset while sharing a package. Claim the controller first.
    pub async fn pulse_shared<G: Gpio<Error: BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        package: &mut Package,
        pin: Line<G::Pin>,
        g: &mut G,
        h: &H,
    ) -> Result<()> {
        if self.irq_driven {
            return Err(Invalid::Pins.into());
        }
        let reset = package
            .reset(Endpoint::Controller)
            .map_err(Invalid::Package)?;
        self.pulse(pin, g, h).await.map_err(gpio)?;
        reset.complete();
        Ok(())
    }
    /// Execute the IRQ recovery waveform under an exclusive package reset.
    /// Retry using the same pins after any error or cancellation.
    pub async fn recover_shared<
        G: Direction<Pin: Eq, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        package: &mut Package,
        lines: Lines<G::Pin>,
        g: &mut G,
        h: &H,
    ) -> Result<()> {
        if lines.reset.pin == lines.data.pin {
            return Err(Invalid::Pins.into());
        }
        let reset = package
            .reset(Endpoint::Controller)
            .map_err(Invalid::Package)?;
        self.recover(lines, g, h).await?;
        reset.complete();
        Ok(())
    }
    /// Recover an independently owned device. The IRQ line must support
    /// output drive during reset. On success use [`Self::start`] after
    /// the controller boots or hand it over to the approved loader.
    pub async fn recover<
        G: Direction<Pin: Eq, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        lines: Lines<G::Pin>,
        g: &mut G,
        h: &H,
    ) -> Result<()> {
        if lines.reset.pin == lines.data.pin {
            return Err(Invalid::Pins.into());
        }
        self.release_irq(g, lines)?;
        enter(h, &mut self.state, State::Recovering);
        self.pending = false;
        self.partial = true;
        self.transaction = false;
        self.negotiated = None;
        self.power = Power::Idle;
        let t = self.config.timeouts;
        let result: Result<()> = async {
            lines.reset.write(g, true).map_err(gpio)?;
            delay(h, t.gap).await;
            self.irq_driven = true;
            lines.data.set_direction(g, Some(true)).map_err(gpio)?;
            delay(h, t.gap).await;
            lines.reset.write(g, false).map_err(gpio)?;
            delay(h, t.active).await;
            for value in [false, true, false] {
                lines.data.write(g, value).map_err(gpio)?;
                delay(h, t.active).await;
            }
            Ok(())
        }
        .await;
        let input = self.release_irq(g, lines);
        let status = if result == Err(Error::Gone) {
            result
        } else {
            input.and(result)
        };
        self.partial = status.is_err();
        enter(
            h,
            &mut self.state,
            if self.partial {
                State::Failed
            } else {
                State::Reset
            },
        );
        status
    }
}
