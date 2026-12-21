//! Summary and EBUF handling. A shared EBUF event in the same snapshot
//! as a DMA completion must be included in the retirement decision.
use super::{Capture, Completion, Frame, Layout, State, raw10::Writer, status::Abort};
use crate::{Events, Fault, Invalid, Result, Snapshot, Wait, zuma::isp_fe};
use hw::{Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, wait::Paced};

/// A generation-tagged view of both interrupt roots.
pub struct IrqHandle<'a, M, const N: usize> {
    bus: crate::IrqHandle<'a, M, N>,
    frame: Frame,
    count: usize,
}
/// Captured roots and leaves. Forward the entire observation to
/// [Capture::on_irq] or [super::Stream::on_irq] before collecting
/// the next one. Replace the handle at every frame boundary.
pub struct Irq<'s> {
    frame: Frame,
    channels: &'s mut [Snapshot],
    ebuf: &'s mut [Snapshot],
}
fn slots(scratch: &mut [Snapshot], count: usize) -> Result<(&mut [Snapshot], &mut [Snapshot])> {
    let scratch = scratch.get_mut(..count).ok_or(Invalid::Storage)?;
    Ok(scratch.split_at_mut(count - 1))
}
impl<M: Mmio, const N: usize> IrqHandle<'_, M, N> {
    /// Snapshot and acknowledge summary, selected channels and EBUF.
    /// Provide [Layout::count] entries. Serialize both hardware roots
    /// through this handler and drain it before starting another command.
    #[inline]
    pub fn take_irq<'s>(&self, scratch: &'s mut [Snapshot]) -> Result<Irq<'s>> {
        let (channels, ebuf) = slots(scratch, self.count)?;
        Ok(Irq {
            frame: self.frame,
            channels: self.bus.take_irq(Layout::SUMMARY, channels)?,
            ebuf: self.bus.take_irq(Layout::EBUF, ebuf)?,
        })
    }
}
impl<'a, M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Capture<'a, M, D, P, N> {
    /// Clone hardware views after submission or abort. Acquire another
    /// handle whenever the transfer generation changes.
    pub fn irq_handle(&self) -> Result<IrqHandle<'a, M, N>>
    where
        M: Clone,
    {
        self.session.receiving()?;
        Ok(IrqHandle {
            bus: self.session.io.irq_handle(),
            frame: self.session.frame,
            count: self.layout.count(),
        })
    }

    /// Bit set of paths still waiting for terminal events.
    #[must_use]
    pub fn waiting(&self) -> u32 {
        let abort = self.session.state == State::Aborting;
        self.channels.iter().fold(0, |mask, c| {
            let ready = if abort {
                c.status.aborted()
            } else if self.writer == Writer::Armed {
                c.status.image_complete()
            } else {
                c.status.complete()
            };
            if c.buffer.active().is_some() && !ready {
                mask | c.port.bit()
            } else {
                mask
            }
        })
    }

    fn join(&mut self, events: Events<'_, '_>) {
        for notice in events {
            if Some(notice.id.code()) == isp_fe::CSIS_CORE_EBUF_CTL.base(0) {
                self.full = true;
                continue;
            }
            for c in &mut self.channels {
                if c.status.observe(c.port, notice) {
                    break;
                }
            }
        }
    }

    fn ready(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        let abort = self.session.state == State::Aborting;
        let channels = self.channels.iter().fold(0, |mask, c| {
            let failed = if abort {
                c.status
                    .overflow
                    .abort
                    .intersects(Abort::DONE | Abort::DMA_DONE)
            } else {
                c.status.failed()
            };
            if failed { mask | c.port.bit() } else { mask }
        });
        if channels != 0 || self.full && !abort {
            return Err(self.session.fail(
                h,
                Fault::Capture {
                    channels,
                    full: self.full,
                }
                .into(),
            ));
        }
        Ok(self.waiting() == 0)
    }

    pub(super) fn retire_ready(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<Completion> {
        if self.writer == Writer::Armed {
            self.disarm_raw10(h).map_err(|e| self.session.fail(h, e))?;
            self.writer = Writer::Ready;
        }
        self.release(h)?;
        Ok(self.session.retire(h))
    }

    /// Process one split-handler observation. An error keeps all
    /// outstanding DMA spans. Abort or reset before reusing them.
    #[inline]
    pub fn on_irq(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        irq: Result<Irq<'_>>,
    ) -> Result<Option<Completion>> {
        self.observe_irq(h, irq)?
            .then(|| self.retire_ready(h))
            .transpose()
    }

    pub(super) fn observe_irq(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        irq: Result<Irq<'_>>,
    ) -> Result<bool> {
        self.session.receiving()?;
        let irq = irq.map_err(|e| {
            if matches!(e, crate::Error::Invalid(Invalid::Storage)) {
                e
            } else {
                self.session.fail(h, e)
            }
        })?;
        if irq.frame != self.session.frame {
            return Err(Invalid::Lease.into());
        }
        let channels = self.session.io.on_irq(h, Ok(irq.channels))?;
        let ebuf = self.session.io.on_irq(h, Ok(irq.ebuf))?;
        self.join(channels);
        self.join(ebuf);
        self.ready(h)
    }

    /// Capture and retire on the owning thread. Use this or a split
    /// handler throughout one operation.
    #[inline]
    pub fn poll(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        scratch: &mut [Snapshot],
    ) -> Result<Option<Completion>> {
        self.observe_poll(h, scratch)?
            .then(|| self.retire_ready(h))
            .transpose()
    }

    pub(super) fn observe_poll(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        scratch: &mut [Snapshot],
    ) -> Result<bool> {
        self.session.receiving()?;
        let (channels, ebuf) = slots(scratch, self.layout.count())?;
        let events = self
            .session
            .io
            .poll(h, Layout::SUMMARY, channels)
            .map_err(|e| self.session.fail(h, e))?;
        self.join(events);
        let events = self
            .session
            .io
            .poll(h, Layout::EBUF, ebuf)
            .map_err(|e| self.session.fail(h, e))?;
        self.join(events);
        self.ready(h)
    }
    /// Poll at a cadence and deadline appropriate to the externally
    /// programmed sensor. Timeout or cancellation permits resumption
    /// with the same owner. The timeout sample is [Self::waiting].
    pub async fn finish(
        &mut self,
        h: &(impl Hal + ?Sized),
        scratch: &mut [Snapshot],
        bound: Bound,
    ) -> Result<Completion> {
        self.wait_ready(h, scratch, bound).await?;
        self.retire_ready(h)
    }

    pub(super) async fn wait_ready(
        &mut self,
        h: &(impl Hal + ?Sized),
        scratch: &mut [Snapshot],
        bound: Bound,
    ) -> Result<()> {
        if bound.poll.is_zero() {
            return Err(Invalid::Interval.into());
        }
        let mut wait = Paced::start(h, Wait::Capture, bound);
        loop {
            if self.observe_poll(h, scratch)? {
                return wait.ready(Ok(()));
            }
            wait.not_yet(self.waiting()).await?;
        }
    }
}
