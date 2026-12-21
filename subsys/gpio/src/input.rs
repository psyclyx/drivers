//! Configured inputs, including lines sampled over a sleeping bus.
//! Share the same bank and pin adapters as the output interface.
pub use crate::output::{Local, Pair, Pin};
use crate::{Gpio, Line};
use core::{convert::Infallible, future::Future};
use hw::{Diag, Kind, Sleep, error::BusError};
/// Physical line reads from worker context.
pub trait Input<B: ?Sized> {
    /// Local selector.
    type Pin: Copy;
    /// Provider-specific failure.
    type Error;
    /// Read the physical level.
    fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Self::Pin,
    ) -> impl Future<Output = Result<bool, Self::Error>>;
}
impl<P: Copy> Line<P> {
    /// Read and translate the line's electrical level.
    pub async fn sense<B: ?Sized, H: Sleep + Diag + ?Sized, G: Input<B, Pin = P> + ?Sized>(
        self,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<bool, G::Error> {
        g.sense(b, h, self.pin)
            .await
            .map(|v| self.invert_if_needed(v))
    }
}
impl<B: ?Sized> Input<B> for () {
    type Pin = Infallible;
    type Error = Kind;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        pin: Infallible,
    ) -> Result<bool, Kind> {
        match pin {}
    }
}
impl<B: ?Sized, G: Gpio + ?Sized> Input<B> for Local<'_, G> {
    type Pin = G::Pin;
    type Error = G::Error;
    fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        _: &H,
        pin: Self::Pin,
    ) -> impl Future<Output = Result<bool, G::Error>> {
        core::future::ready(self.0.get(pin))
    }
}
impl<B: ?Sized, A: Input<B> + ?Sized, C: Input<B> + ?Sized> Input<B> for Pair<'_, A, C>
where
    A::Error: BusError,
    C::Error: BusError,
{
    type Pin = Pin<A::Pin, C::Pin>;
    type Error = Kind;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Self::Pin,
    ) -> Result<bool, Kind> {
        match pin {
            Pin::First(p) => self.0.sense(b, h, p).await.map_err(|e| e.bus_kind()),
            Pin::Second(p) => self.1.sense(b, h, p).await.map_err(|e| e.bus_kind()),
        }
    }
}
