//! Borrow one transport at a time from a shared host-owned context.
use crate::{
    Buck, Cycle, Envelope, Gate, GateMode, Mode, Point, Pump, Reduction, Route, Source, Step,
};
use hw::{Diag, Sleep};

/// Connect one provider to a transport within `C`. Two projections can
/// select the same bus. A mutable borrow of the outer context then
/// serializes the operations even for providers on separate controllers.
/// No bus selection occurs when reading a cached capability.
///
/// ```
/// struct Buses { a:u8,b:u8 }
/// let mut provider=();
/// let mut buses=Buses{a:1,b:2};
/// let port=charger::Projection{provider:&mut provider, bus:|c:&mut Buses|&mut c.b};
/// assert_eq!(*(port.bus)(&mut buses),2);
/// ```
pub struct Projection<'a, T: ?Sized, C: ?Sized, B: ?Sized> {
    /// Source, primary charger, pump or connector.
    pub provider: &'a mut T,
    /// Select its physical transport.
    pub bus: fn(&mut C) -> &mut B,
}
impl<T: Source<B> + ?Sized, C: ?Sized, B: ?Sized> Source<C> for Projection<'_, T, C, B> {
    type Error = T::Error;
    fn envelope(&self) -> Result<Envelope, Self::Error> {
        self.provider.envelope()
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        mode: Mode,
    ) -> Result<Point, Self::Error> {
        self.provider.set((self.bus)(c), h, mode).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<Point, Self::Error> {
        self.provider.check((self.bus)(c), h).await
    }
}
impl<T: Buck<B> + ?Sized, C: ?Sized, B: ?Sized> Buck<C> for Projection<'_, T, C, B> {
    type Error = T::Error;
    async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        r: Route,
    ) -> Result<(), Self::Error> {
        self.provider.route((self.bus)(c), h, r).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<(), Self::Error> {
        self.provider.check((self.bus)(c), h).await
    }
}
impl<T: Pump<B> + ?Sized, C: ?Sized, B: ?Sized> Pump<C> for Projection<'_, T, C, B> {
    type Error = T::Error;
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        source: Envelope,
        target: Cycle,
    ) -> Result<Point, Self::Error> {
        self.provider
            .prepare((self.bus)(c), h, source, target)
            .await
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        confirmed: Point,
    ) -> Result<(), Self::Error> {
        self.provider.enable((self.bus)(c), h, confirmed).await
    }
    async fn step<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        confirmed: Point,
    ) -> Result<Step, Self::Error> {
        self.provider.step((self.bus)(c), h, confirmed).await
    }
    async fn reduce<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        confirmed: Point,
    ) -> Result<Option<Reduction>, Self::Error> {
        self.provider.reduce((self.bus)(c), h, confirmed).await
    }
    async fn stop<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<(), Self::Error> {
        self.provider.stop((self.bus)(c), h).await
    }
}
impl<T: Gate<B> + ?Sized, C: ?Sized, B: ?Sized> Gate<C> for Projection<'_, T, C, B> {
    type Error = T::Error;
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        mode: GateMode,
    ) -> Result<(), Self::Error> {
        self.provider.gate((self.bus)(c), h, mode).await
    }
    async fn plugged<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<bool, Self::Error> {
        self.provider.plugged((self.bus)(c), h).await
    }
}
