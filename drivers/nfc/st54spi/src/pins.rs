//! Platform-provided GPIO and MOSI selection.
use crate::{
    Invalid, Power,
    error::{bus, pin},
};
use gpio::{Direction, Gpio, Line};
use hw::error::BusError;
use hw::{Diag, Sleep};
use spi::{
    Client, Spi, Transfer,
    external::{Preflight, Select, State},
};
/// Optional control lines, using logical GPIO levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    /// Element reset or power request.
    Reset,
    /// Chip enable.
    Enable,
}

/// Bus-independent pin access. Supply the appropriate pin groups
/// and perform any required pin-controller readbacks here.
pub trait Pins {
    /// GPIO or pin mux fault.
    type Error: BusError;
    /// Set one logical GPIO level.
    fn set(&mut self, which: Signal, level: bool) -> Result<(), Self::Error>;
    /// Get one logical GPIO level.
    fn get(&self, which: Signal) -> Result<bool, Self::Error>;
    /// Route MOSI to SPI for output or return it to its idle state.
    fn mosi(&mut self, spi: bool) -> Result<(), Self::Error>;
}
/// Adapter for a common GPIO owner and a pin-mux operation. Choose
/// [`Line::active_low`] to match the polarity in the GPIO binding.
pub struct GpioPins<G: Gpio, F> {
    /// Controller for the two logical signals.
    pub gpio: G,
    /// Logical reset.
    pub reset: Option<Line<G::Pin>>,
    /// Optional chip enable.
    pub enable: Option<Line<G::Pin>>,
    /// Route or park the output data pin.
    pub select: F,
}
impl<G: Gpio, F: FnMut(&mut G, bool) -> Result<(), G::Error>> Pins for GpioPins<G, F>
where
    G::Error: BusError,
{
    type Error = hw::Kind;
    fn set(&mut self, which: Signal, level: bool) -> Result<(), Self::Error> {
        let line = match which {
            Signal::Reset => self.reset,
            Signal::Enable => self.enable,
        };
        line.ok_or(hw::Kind::Invalid)?
            .write(&mut self.gpio, level)
            .map_err(|e| e.bus_kind())
    }
    fn get(&self, which: Signal) -> Result<bool, Self::Error> {
        let line = match which {
            Signal::Reset => self.reset,
            Signal::Enable => self.enable,
        };
        line.ok_or(hw::Kind::Invalid)?
            .read(&self.gpio)
            .map_err(|e| e.bus_kind())
    }
    fn mosi(&mut self, spi: bool) -> Result<(), Self::Error> {
        (self.select)(&mut self.gpio, spi).map_err(|e| e.bus_kind())
    }
}

impl<G: Gpio<Pin: Eq>, F> GpioPins<G, F> {
    /// Borrow an external GPIO chip select from the same pin owner.
    /// Supply a push-pull output configured inactive with reliable
    /// immediate readback of the driven level. Retain its selector
    /// across temporary raw and T=1 links.
    pub fn selected<'a>(
        &'a mut self,
        selector: &'a mut Select,
        cs: Line<G::Pin>,
    ) -> crate::Result<Selected<'a, G, F>> {
        if [self.reset, self.enable]
            .into_iter()
            .flatten()
            .any(|p| p.pin == cs.pin)
        {
            return Err(Invalid::Pins.into());
        }
        Ok(Selected {
            pins: self,
            selector,
            cs,
        })
    }
}

impl<G: Direction<Pin: Eq, Error: BusError>, F: FnMut(&mut G, bool) -> Result<(), G::Error>>
    GpioPins<G, F>
{
    /// Initialize the owned, pre-muxed control lines before a cold start.
    /// Keep the SPI adapter idle and hold any shared power and reset
    /// claims. Skip this operation on a live handoff.
    /// linux: st54spi_parse_dt, GPIOD_OUT_HIGH and GPIOD_OUT_LOW.
    pub fn prepare(&mut self, power: Power) -> crate::Result<()> {
        if self
            .reset
            .zip(self.enable)
            .is_some_and(|(a, b)| a.pin == b.pin)
            || (power.has(Signal::Enable) && self.enable.is_none())
            || (power.has(Signal::Reset) && self.reset.is_none())
        {
            return Err(Invalid::Pins.into());
        }
        if power.switched() {
            self.mosi(false).map_err(pin)?;
        }
        if power.has(Signal::Reset) {
            self.reset
                .ok_or(Invalid::Pins)?
                .set_direction(&mut self.gpio, Some(power.switched()))
                .map_err(pin)?;
        }
        if power.has(Signal::Enable) {
            self.enable
                .ok_or(Invalid::Pins)?
                .set_direction(&mut self.gpio, Some(true))
                .map_err(pin)?;
        }
        Ok(())
    }
}

/// Combine SPI with a single, exclusively borrowed pin controller.
/// Ordinary [`Pins`] providers use their master's own CS. [`Selected`]
/// borrows the GPIO owner again for CS after any MOSI transition,
/// so two pin handles never race on the same data register.
pub trait Connection<S: Spi + ?Sized> {
    /// Reset, power and MOSI controls.
    type Controls: Pins;
    /// Access controls when it is safe to change the output mux.
    fn controls(&mut self) -> crate::Result<&mut Self::Controls>;
    /// Run one complete SPI transaction on the selected port.
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut S,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = crate::Result<()>>;
}
impl<S: Spi + ?Sized, P: Pins> Connection<S> for P {
    type Controls = P;
    fn controls(&mut self) -> crate::Result<&mut P> {
        Ok(self)
    }
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut S,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> crate::Result<()> {
        spi.transfer(h, client, ops).await.map_err(bus)
    }
}

/// Shared-bank GPIO control and external select. Lend this value in
/// place of the usual [`Pins`] for messages and [`crate::t1::Card::link`].
pub struct Selected<'a, G: Gpio, F> {
    pins: &'a mut GpioPins<G, F>,
    selector: &'a mut Select,
    cs: Line<G::Pin>,
}
impl<G: Gpio<Error: BusError>, F> Selected<'_, G, F> {
    /// Release any outstanding assertion after quiescing the master.
    /// Retry an interrupted release before restoring MOSI or resetting.
    pub async fn release(&mut self, h: &(impl Sleep + ?Sized)) -> crate::Result<()> {
        self.selector
            .release(h, |on| self.cs.write_checked(&mut self.pins.gpio, on))
            .await
            .map_err(pin)
    }
}
impl<
    S: Preflight + ?Sized,
    G: Gpio<Error: BusError>,
    F: FnMut(&mut G, bool) -> Result<(), G::Error>,
> Connection<S> for Selected<'_, G, F>
{
    type Controls = GpioPins<G, F>;
    fn controls(&mut self) -> crate::Result<&mut Self::Controls> {
        if self.selector.state() != State::Idle {
            return Err(Invalid::State.into());
        }
        Ok(self.pins)
    }
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        spi: &mut S,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> crate::Result<()> {
        self.selector
            .port(spi, |on| self.cs.write_checked(&mut self.pins.gpio, on))
            .transfer(h, client, ops)
            .await
            .map_err(bus)
    }
}
