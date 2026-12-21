//! Configured outputs that can require a bus transaction.
//!
//! A host may lend the same I²C or SPMI adapter to the line and its
//! consumer. [`Local`] adapts a synchronous GPIO bank, and [`Pair`]
//! combines two controllers without a registry or numbering convention.
use crate::{Gpio, Line};
use core::{convert::Infallible, future::Future};
use hw::{Diag, Kind, Sleep, error::BusError};

/// One or more already configured outputs.
pub trait Output<B: ?Sized> {
    /// Controller-specific selector.
    type Pin: Copy;
    /// Controller or transport error.
    type Error;
    /// Drive a physical level. Repeating the request is idempotent.
    fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Self::Pin,
        high: bool,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<P: Copy> Line<P> {
    /// Translate a logical state and drive a bus-backed output.
    pub async fn drive<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        self,
        g: &mut G,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<(), G::Error> {
        g.drive(b, h, self.pin, self.invert_if_needed(on)).await
    }
}
impl<B: ?Sized> Output<B> for () {
    type Pin = Infallible;
    type Error = Kind;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        pin: Infallible,
        _: bool,
    ) -> Result<(), Kind> {
        match pin {}
    }
}
/// Lend an MMIO controller as a group of outputs.
pub struct Local<'a, G: ?Sized>(pub &'a mut G);
impl<B: ?Sized, G: Gpio + ?Sized> Output<B> for Local<'_, G> {
    type Pin = G::Pin;
    type Error = G::Error;
    fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        pin: Self::Pin,
        high: bool,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        core::future::ready(self.0.set(pin, high))
    }
}
/// Borrow configured, readable push-pull outputs as a synchronous bank.
/// Every write includes a readback, including the initial level set by
/// [`crate::Direction`]. Inputs and [`crate::Interrupt`] operations
/// pass through unchanged. Restrict the
/// borrow to compatible pins. See [`Line::write_checked`] for the timing,
/// ownership and recovery requirements.
///
/// Wrap just one side of a [`Pair`] for mixed hardware. Do not combine
/// this adapter with explicit checked line methods, which would sample
/// twice on success.
pub struct Checked<'a, G: ?Sized>(pub &'a mut G);
impl<G: Gpio + ?Sized> Gpio for Checked<'_, G>
where
    G::Error: BusError,
{
    type Pin = G::Pin;
    type Error = Kind;
    fn get(&self, pin: Self::Pin) -> Result<bool, Kind> {
        self.0.get(pin).map_err(|e| e.bus_kind())
    }
    fn set(&mut self, pin: Self::Pin, high: bool) -> Result<(), Kind> {
        Line {
            pin,
            active_low: false,
        }
        .write_checked(self.0, high)
    }
}
impl<G: crate::Direction + ?Sized> crate::Direction for Checked<'_, G>
where
    G::Error: BusError,
{
    fn set_direction(&mut self, pin: Self::Pin, level: Option<bool>) -> Result<(), Kind> {
        match level {
            Some(high) => Line {
                pin,
                active_low: false,
            }
            .output_checked(self.0, high),
            None => self.0.set_direction(pin, None).map_err(|e| e.bus_kind()),
        }
    }
}

impl<G: crate::Interrupt + ?Sized> crate::Interrupt for Checked<'_, G>
where
    G::Error: BusError,
{
    fn interrupt(&mut self, pin: Self::Pin, t: crate::Trigger) -> Result<(), Kind> {
        self.0.interrupt(pin, t).map_err(|e| e.bus_kind())
    }
    fn mask(&mut self, pin: Self::Pin) -> Result<(), Kind> {
        self.0.mask(pin).map_err(|e| e.bus_kind())
    }
    fn take_irq(&mut self, pin: Self::Pin) -> Result<bool, Kind> {
        self.0.take_irq(pin).map_err(|e| e.bus_kind())
    }
}

/// Pin on one of two controllers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin<A, B> {
    /// First bank.
    First(A),
    /// Second bank.
    Second(B),
}
/// Combine two synchronous banks or two banks on a shared bus. Both
/// synchronous banks must implement [`crate::Direction`] to allow
/// switching line directions. Errors retain the driver-independent kind.
pub struct Pair<'a, A: ?Sized, C: ?Sized>(pub &'a mut A, pub &'a mut C);
impl<B: ?Sized, A: Output<B> + ?Sized, C: Output<B> + ?Sized> Output<B> for Pair<'_, A, C>
where
    A::Error: BusError,
    C::Error: BusError,
{
    type Pin = Pin<A::Pin, C::Pin>;
    type Error = Kind;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Self::Pin,
        high: bool,
    ) -> Result<(), Kind> {
        match pin {
            Pin::First(p) => self.0.drive(b, h, p, high).await.map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.drive(b, h, p, high).await.map_err(|e| e.bus_kind()),
        }
    }
}
impl<A: Gpio + ?Sized, C: Gpio + ?Sized> Gpio for Pair<'_, A, C>
where
    A::Error: BusError,
    C::Error: BusError,
{
    type Pin = Pin<A::Pin, C::Pin>;
    type Error = Kind;
    fn get(&self, pin: Self::Pin) -> Result<bool, Kind> {
        match pin {
            Pin::First(p) => self.0.get(p).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.get(p).map_err(|e| e.bus_kind()),
        }
    }
    fn set(&mut self, pin: Self::Pin, high: bool) -> Result<(), Kind> {
        match pin {
            Pin::First(p) => self.0.set(p, high).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.set(p, high).map_err(|e| e.bus_kind()),
        }
    }
}
impl<A: crate::Direction + ?Sized, C: crate::Direction + ?Sized> crate::Direction for Pair<'_, A, C>
where
    A::Error: BusError,
    C::Error: BusError,
{
    fn set_direction(&mut self, pin: Self::Pin, level: Option<bool>) -> Result<(), Kind> {
        match pin {
            Pin::First(p) => self.0.set_direction(p, level).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.set_direction(p, level).map_err(|e| e.bus_kind()),
        }
    }
}
impl<A: crate::Interrupt + ?Sized, C: crate::Interrupt + ?Sized> crate::Interrupt for Pair<'_, A, C>
where
    A::Error: BusError,
    C::Error: BusError,
{
    fn interrupt(&mut self, pin: Self::Pin, t: crate::Trigger) -> Result<(), Kind> {
        match pin {
            Pin::First(p) => self.0.interrupt(p, t).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.interrupt(p, t).map_err(|e| e.bus_kind()),
        }
    }
    fn mask(&mut self, pin: Self::Pin) -> Result<(), Kind> {
        match pin {
            Pin::First(p) => self.0.mask(p).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.mask(p).map_err(|e| e.bus_kind()),
        }
    }
    fn take_irq(&mut self, pin: Self::Pin) -> Result<bool, Kind> {
        match pin {
            Pin::First(p) => self.0.take_irq(p).map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.take_irq(p).map_err(|e| e.bus_kind()),
        }
    }
}
