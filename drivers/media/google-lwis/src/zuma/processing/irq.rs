//! Bounded regular-bank collection. All roots of an exclusive worker
//! are sampled together so a fault on a separate line wins over frame
//! completion. Keep the old handler drained across every rearm.

use super::{Completion, Frame, MAX, Processor, State};
use crate::{Invalid, Result, Wait, irq};
use hw::{Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, wait::Paced};

/// Acknowledged bank flags for one submission generation.
#[must_use]
#[derive(Debug)]
pub struct Irq {
    frame: Frame,
    raw: [[u32; 2]; MAX],
}
impl Irq {
    fn collect(
        frame: Frame,
        count: usize,
        mut take: impl FnMut(usize) -> Result<(u64, u64)>,
    ) -> Result<Option<Self>> {
        let mut raw = [[0; 2]; MAX];
        let mut claimed = false;
        for (i, row) in raw.iter_mut().take(count).enumerate() {
            let (events, lost) = take(i)?;
            claimed |= (events | lost) != 0;
            *row = [events as u32, lost as u32];
        }
        Ok(claimed.then_some(Self { frame, raw }))
    }
}

/// Cloned register windows and one generation. Deliver every result to
/// [Processor::on_irq] before the next submit, abort or reset.
pub struct IrqHandle<'a, M, const N: usize> {
    bus: crate::IrqHandle<'a, M, N>,
    frame: Frame,
    count: usize,
}
impl<M: Mmio, const N: usize> IrqHandle<'_, M, N> {
    /// Read and acknowledge owned bits, including pending overflows.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        Irq::collect(self.frame, self.count, |i| self.bus.direct(i))
    }
}
impl<'a, M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Processor<'a, M, D, P, N> {
    /// Obtain a hard handler for the active submission or abort.
    pub fn irq_handle(&self) -> Result<IrqHandle<'a, M, N>>
    where
        M: Clone,
    {
        self.session.receiving()?;
        Ok(IrqHandle {
            bus: self.session.io.irq_handle(),
            frame: self.session.frame,
            count: self.stage.count(),
        })
    }

    /// Consume a complete sample once. A stale generation cannot retire
    /// an operation. An error or ambiguous end leaves every range leased.
    #[inline]
    pub fn on_irq(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        sample: Result<Option<Irq>>,
    ) -> Result<Option<Completion>> {
        self.session.receiving()?;
        let Some(irq) = sample.map_err(|e| self.session.fail(h, e))? else {
            return Ok(None);
        };
        if irq.frame != self.session.frame {
            return Err(Invalid::Lease.into());
        }
        let abort = self.state() == State::Aborting;
        if !self
            .report
            .accumulate(self.stage, abort, &irq.raw)
            .map_err(|e| self.session.fail(h, e))?
        {
            return Ok(None);
        }
        self.release(h)?;
        Ok(Some(self.session.retire(h)))
    }

    /// Collect directly on the worker, in place of a split handler.
    #[inline]
    pub fn poll(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Option<Completion>> {
        self.session.receiving()?;
        let io = &self.session.io;
        let sample = Irq::collect(self.session.frame, self.stage.count(), |i| {
            irq::direct(&io.blocks, io.cfg.banks, i)
        });
        self.on_irq(h, sample)
    }

    /// Wait within a caller-selected frame budget. Timeout or
    /// cancellation permits resuming the same lease. The timeout sample
    /// is [Self::waiting].
    pub async fn finish(&mut self, h: &(impl Hal + ?Sized), bound: Bound) -> Result<Completion> {
        if !bound.is_paced() {
            return Err(Invalid::Interval.into());
        }
        let mut wait = Paced::start(h, Wait::Processing, bound);
        loop {
            if let Some(result) = self.poll(h)? {
                return wait.ready(Ok(result));
            }
            wait.not_yet(self.waiting()).await?;
        }
    }
}
