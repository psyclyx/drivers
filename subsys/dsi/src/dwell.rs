//! Minimum panel settling intervals across cancellation.
//! linux: dsi_panel_tx_cmd_set, cm4_enable and cm4_disable.

use crate::{Dsi, Message};
use core::time::Duration;
use hw::{Diag, Sleep, wait::Delay};

/// Panel settling interval for a single serialized panel. Keep the same
/// monotonic clock throughout. A dropped command future may have reached
/// the panel. Quiesce the transport, then call [Self::settle] before
/// resetting the panel or dropping power. No packet is replayed.
#[derive(Debug, Default)]
pub struct Dwell {
    requested: Duration,
    settling: Delay,
}

impl Dwell {
    /// A command or its delay has not yet completed.
    pub const fn pending(&self) -> bool {
        !self.requested.is_zero() || self.settling.pending()
    }
    /// Satisfy an interrupted delay. For an unconfirmed transfer the
    /// entire interval starts after host recovery. For a confirmed
    /// transfer only the remaining time is required.
    pub fn settle<H: Sleep + ?Sized>(&mut self, h: &H) -> impl Future<Output = ()> {
        if !self.requested.is_zero() {
            self.settling
                .arm(h.now(), core::mem::take(&mut self.requested));
        }
        self.settling.finish(h)
    }
    async fn begin<H: Sleep + ?Sized>(&mut self, h: &H, hold: Duration) {
        self.settle(h).await;
        self.requested = hold;
    }
    /// Wait first for any earlier operation, then start a separate
    /// minimum interval, e.g. before a sleep command. Resume a cancelled
    /// interval with [Self::settle]. Another call requests a new interval.
    pub async fn hold<H: Sleep + ?Sized>(&mut self, h: &H, duration: Duration) {
        self.begin(h, duration).await;
        self.settle(h).await;
    }
    /// Issue one complete panel operation such as a reset edge. For a
    /// packet, the operation must flush any batch before returning.
    /// Resolve transport errors before the next operation.
    pub async fn run<H: Sleep + ?Sized, T, E>(
        &mut self,
        h: &H,
        hold: Duration,
        issue: impl AsyncFnOnce() -> Result<T, E>,
    ) -> Result<T, E> {
        self.begin(h, hold).await;
        let value = issue().await?;
        self.settle(h).await;
        Ok(value)
    }
    /// Transfer one packet and honor its minimum settling interval.
    /// Close the host batch when a delay is required.
    pub async fn transfer<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mut message: Message<'_>,
        rx: &mut [u8],
        hold: Duration,
    ) -> Result<usize, B::Error> {
        message.flags.last |= !hold.is_zero();
        self.begin(h, hold).await;
        let n = b.transfer(h, message, rx).await?;
        self.settle(h).await;
        Ok(n)
    }
}
