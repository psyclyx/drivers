//! Deliver a raw register transfer, then withhold its completion.
//! This models the point where cancellation cannot retract a side effect.

use cirrus_dsp::{Error, Register, Transport};
use hw::{Diag, Sleep};

/// Fault adapter for a single cancellation point. Count transactions from 1.
pub struct PauseAfter<T> {
    inner: T,
    at: usize,
    transferred: usize,
    writes: usize,
    writes_only: bool,
}
impl<T> PauseAfter<T> {
    /// Pause after a successful read or write at the selected position.
    pub const fn new(inner: T, at: usize) -> Self {
        Self {
            inner,
            at,
            transferred: 0,
            writes: 0,
            writes_only: false,
        }
    }
    /// Count only successful writes when selecting the pause position.
    pub fn write(inner: T, at: usize) -> Self {
        Self {
            writes_only: true,
            ..Self::new(inner, at)
        }
    }
    /// Number of completed transfers, including a pending completion.
    pub const fn transfers(&self) -> usize {
        self.transferred
    }
    /// Number of completed writes, including a pending completion.
    pub const fn writes(&self) -> usize {
        self.writes
    }
    /// Return the port after dropping or completing the transfer future.
    pub fn into_inner(self) -> T {
        self.inner
    }
    async fn done(&mut self, write: bool) {
        self.transferred += 1;
        if write {
            self.writes += 1;
        }
        let pause = if self.writes_only {
            write && self.writes == self.at
        } else {
            self.transferred == self.at
        };
        if pause {
            core::future::pending::<()>().await;
        }
    }
}
impl<T: Transport> Transport for PauseAfter<T> {
    type Error = T::Error;
    fn image_error(e: Error) -> Self::Error {
        T::image_error(e)
    }
    fn max_payload(&self) -> usize {
        self.inner.max_payload()
    }
    async fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &mut [u8],
    ) -> Result<(), Self::Error> {
        self.inner.read_raw(h, reg, data).await?;
        self.done(false).await;
        Ok(())
    }
    async fn write_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &[u8],
    ) -> Result<(), Self::Error> {
        self.inner.write_raw(h, reg, data).await?;
        self.done(true).await;
        Ok(())
    }
}
