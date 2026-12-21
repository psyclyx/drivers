//! SPI, GPIO and IRQ providers.
//!
//! linux: qm35-spi.c hsspi_irqs_setup, qm35_ss_rdy_handler,
//! qm35_irq_handler and qm35_exton_handler.
use crate::{Invalid, Result, gpio_error};
use gpio::{Gpio, Interrupt, Level, Line, Trigger};
use hw::{Diag, Sleep, error::BusError};
use spi::{Client, Select, Spi, Transfer};

/// SPI host and sideband signals. Count rising READY edges independently
/// of the main owner when the IRQ provider supports it.
pub trait Link: Spi + Gpio<Error: BusError> {
    /// Monotonic wrapping count of SS_READY assertions. Supplying one
    /// prevents reuse of a stale high level after an SPI message.
    fn ready_epoch(&self) -> Option<u64> {
        None
    }
}

/// Borrow a running SPI host and GPIO provider. A platform with multiple
/// pin banks can dispatch by its own [`Gpio::Pin`] type.
pub struct Adapter<'a, S: ?Sized, G: ?Sized> {
    /// Host.
    pub spi: &'a mut S,
    /// Sideband pins.
    pub gpio: &'a mut G,
    /// Optional IRQ counter maintained by the host.
    pub epoch: Option<&'a (dyn Fn() -> u64 + Sync)>,
}
impl<'a, S: ?Sized, G: ?Sized> Adapter<'a, S, G> {
    /// Level-polling adapter.
    pub fn new(spi: &'a mut S, gpio: &'a mut G) -> Self {
        Self {
            spi,
            gpio,
            epoch: None,
        }
    }
}
impl<S: Spi + ?Sized, G: ?Sized> Spi for Adapter<'_, S, G> {
    type Error = S::Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        self.spi.transfer(h, client, ops)
    }
}
impl<S: Select + ?Sized, G: ?Sized> Select for Adapter<'_, S, G> {
    fn set_cs(
        &mut self,
        h: &(impl Diag + ?Sized),
        client: Client,
        asserted: bool,
    ) -> core::result::Result<(), Self::Error> {
        self.spi.set_cs(h, client, asserted)
    }
}
impl<S: ?Sized, G: Gpio + ?Sized> Gpio for Adapter<'_, S, G> {
    type Pin = G::Pin;
    type Error = G::Error;
    fn get(&self, pin: Self::Pin) -> core::result::Result<bool, Self::Error> {
        self.gpio.get(pin)
    }
    fn set(&mut self, pin: Self::Pin, high: bool) -> core::result::Result<(), Self::Error> {
        self.gpio.set(pin, high)
    }
}
impl<S: Spi + ?Sized, G: Gpio<Error: BusError> + ?Sized> Link for Adapter<'_, S, G> {
    fn ready_epoch(&self) -> Option<u64> {
        self.epoch.map(|read| read())
    }
}
/// Sideband lines, expressed in logical polarity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins<P> {
    /// Reset asserted. Required for ROM entry and on-device recovery.
    pub reset: Option<Line<P>>,
    /// SS_READY input.
    pub ready: Line<P>,
    /// SS_IRQ input.
    pub output: Line<P>,
    /// EXTON input, high while awake.
    pub exton: Option<Line<P>>,
    /// Wake request output.
    pub wake: Option<Line<P>>,
    /// Optional alternate wake pin routed separately from hardware CS.
    pub wake_cs: Option<Line<P>>,
}
impl<P: Copy + Eq> Pins<P> {
    pub(crate) fn validate(self) -> Result<()> {
        let pins = [
            self.reset,
            Some(self.ready),
            Some(self.output),
            self.exton,
            self.wake,
            self.wake_cs,
        ];
        for (i, line) in pins.iter().enumerate() {
            if let Some(p) = line
                && pins[..i].iter().flatten().any(|other| p.pin == other.pin)
            {
                return Err(Invalid::Wiring.into());
            }
        }
        Ok(())
    }
}
impl<P: Copy> Pins<P> {
    pub(crate) fn wake<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        self,
        g: &mut G,
        on: bool,
    ) -> Result<()> {
        for p in [self.wake_cs, self.wake].into_iter().flatten() {
            p.write(g, on).map_err(gpio_error)?;
        }
        Ok(())
    }
    pub(crate) fn reset<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        self,
        g: &mut G,
        on: bool,
    ) -> Result<()> {
        if let Some(line) = self.reset {
            line.write(g, on).map_err(gpio_error)?;
        }
        Ok(())
    }
}

/// Captured interrupt source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Irq {
    /// SS_READY rising.
    Ready,
    /// SS_IRQ asserted.
    Output,
    /// EXTON falling.
    Sleep,
}
/// GPIO IRQ handoff. Use the read-only operations in the handler.
/// Serialize the worker operations with that handler and mask the
/// parent route before changing delivery. On errors keep the parent
/// masked and retry [`Self::mask`] before releasing resources.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<P>(pub(crate) Pins<P>);
impl<P: Copy> IrqHandle<P> {
    /// Enable SS_READY assertions and, where wired, EXTON deassertions.
    /// Use before releasing reset. Count latched READY edges even if the
    /// line has since fallen. [`Link::ready_epoch`] provides that count
    /// to the SPI worker, which also checks the live level.
    pub fn arm_edges<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<()> {
        let ready = self.0.ready;
        g.interrupt(ready.pin, ready.trigger(Trigger::Rising))
            .map_err(gpio_error)?;
        if let Some(exton) = self.0.exton {
            g.interrupt(exton.pin, exton.trigger(Trigger::Falling))
                .map_err(gpio_error)?;
        }
        Ok(())
    }
    /// Enable SS_IRQ after draining. On [`Level::Pending`] the line
    /// stays masked. Service the pending output on the worker.
    pub fn arm_output<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<Level> {
        self.0.output.arm_level(g, true).map_err(gpio_error)
    }
    /// Mask and acknowledge SS_IRQ. Forward a still asserted level
    /// to [`crate::Controller::on_irq`] before draining.
    pub fn mask_output<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<Option<Irq>> {
        Ok(self
            .0
            .output
            .mask_level(g)
            .map_err(gpio_error)?
            .then_some(Irq::Output))
    }
    /// Mask and acknowledge all three sources before shutdown. Discard
    /// any queued work and edge counts across the power transition.
    pub fn mask<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(&self, g: &mut G) -> Result<()> {
        for p in [Some(self.0.output), Some(self.0.ready), self.0.exton]
            .into_iter()
            .flatten()
        {
            g.mask(p.pin).map_err(gpio_error)?;
            g.take_irq(p.pin).map_err(gpio_error)?;
        }
        Ok(())
    }
    /// Validate a captured edge or level against the live input.
    pub fn take_irq<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &G,
        source: Irq,
    ) -> Result<Option<Irq>> {
        self.sample(source, |pin| g.get(pin))
    }
    /// Sample a line through an independent IRQ handle while the SPI
    /// worker holds the GPIO owner. Supply physical levels, for example
    /// `sample(source, |pin| handle.level(pin))`. Count READY assertions
    /// before handing them to the serialized worker.
    pub fn sample<E: BusError>(
        &self,
        source: Irq,
        level: impl FnOnce(P) -> core::result::Result<bool, E>,
    ) -> Result<Option<Irq>> {
        let line = match source {
            Irq::Ready => self.0.ready,
            Irq::Output => self.0.output,
            Irq::Sleep => self.0.exton.ok_or(Invalid::Wiring)?,
        };
        let high = level(line.pin).map_err(gpio_error)?;
        let asserted = line.invert_if_needed(high) ^ (source == Irq::Sleep);
        Ok(asserted.then_some(source))
    }
}
