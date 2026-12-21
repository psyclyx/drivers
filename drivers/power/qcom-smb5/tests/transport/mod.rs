//! Cancel at any completed transfer, including a write that took effect.
use core::cell::Cell;
use hw::{Diag, Sleep};
use i2c::{Adapter, I2c};
use spmi::{Data, Peripheral, Spmi};
pub(super) struct Cut<'a, T> {
    pub(super) bus: T,
    pub(super) count: &'a Cell<usize>,
    pub(super) at: usize,
}
impl<T> Cut<'_, T> {
    async fn boundary(&self) {
        let count = self.count.get() + 1;
        self.count.set(count);
        if count == self.at {
            core::future::pending::<()>().await;
        }
    }
}
impl<B: Spmi> Spmi for Cut<'_, B> {
    type Error = B::Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> Result<(), Self::Error> {
        self.bus.transfer(h, page, offset, data).await?;
        self.boundary().await;
        Ok(())
    }
}
impl<B: Adapter> Adapter for Cut<'_, B> {
    type Error = B::Error;
    fn functionality(&self) -> i2c::Func {
        self.bus.functionality()
    }
}
impl<B: I2c> I2c for Cut<'_, B> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [i2c::Msg<'_>],
    ) -> Result<(), Self::Error> {
        self.bus.transfer(h, msgs).await?;
        self.boundary().await;
        Ok(())
    }
}
