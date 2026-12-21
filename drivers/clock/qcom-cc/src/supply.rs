//! Clock voltage votes over shared regulator interfaces.
use crate::Rail;
use hw::{Diag, Sleep, error::BusError};
use regulator::Level;
/// Pair of supply votes. Level zero releases this provider's request.
pub trait Power {
    /// Supply error.
    type Error: BusError;
    /// Update one rail, waiting for it to settle.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}
/// Two dedicated [`regulator::Level`] ports sharing a transport.
pub struct Rails<'a, B: ?Sized, C: ?Sized, M: ?Sized> {
    /// Transport.
    pub bus: &'a mut B,
    /// Core.
    pub cx: &'a mut C,
    /// Memory.
    pub mx: &'a mut M,
}
impl<B: ?Sized, C: Level<B> + ?Sized, M: Level<B> + ?Sized> Power for Rails<'_, B, C, M> {
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        match rail {
            Rail::Cx => self
                .cx
                .level(self.bus, h, level)
                .await
                .map_err(|e| e.bus_kind()),
            Rail::Mx => self
                .mx
                .level(self.bus, h, level)
                .await
                .map_err(|e| e.bus_kind()),
        }
    }
}
