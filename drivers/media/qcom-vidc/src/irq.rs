//! OX notifications. The split top half samples and clears only the
//! hardware interrupt. A serialized owner drains the HFI queues.
use crate::{
    Controller, Error, Event, Fault, Id, Invalid, Notice, Operation, Result, Sources, Token, Wait,
    ctrl::read, regs as r, transport::Queue,
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, wait};
use vidc_hfi::Payload;

/// Result of copying a diagnostic packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Diagnostic {
    /// Message type for debug, none for coverage.
    pub kind: Option<u32>,
    /// Raw firmware timestamp.
    pub timestamp: u64,
    /// Bytes copied.
    pub bytes: usize,
    /// Reported byte length including any NUL terminator.
    pub total: usize,
}

/// Captured interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// All asserted wrapper source bits.
    pub sources: Sources,
}
/// MMIO-only interrupt top half. Use only while the aperture is powered.
pub struct IrqHandle<M> {
    regs: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture and acknowledge without waiting or touching DMA.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs)
    }
}
#[inline]
pub(crate) fn take(regs: &impl Mmio) -> Result<Option<Irq>> {
    let sources = Sources(read(regs, r::INTR_STATUS)?);
    if !sources.intersects(Sources::MESSAGE | Sources::WATCHDOG | Sources::IDLE) {
        return Ok(None);
    }
    regs.write(r::SOFT_CLR, 1);
    read(regs, r::INTR_STATUS)?;
    Ok(Some(Irq { sources }))
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize, F: video::Memory>
    Controller<'_, M, D, S, N, F>
{
    /// Clone only the MMIO view for interrupt service.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }
    /// Handle a captured interrupt. A watchdog always requires a reset.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<()> {
        self.running()?;
        if irq.sources.contains(Sources::WATCHDOG) {
            return Err(self.fail(h, Fault::Watchdog.into()));
        }
        Ok(())
    }
    /// Drain one response after a separately acknowledged interrupt.
    /// Repeat until this returns none. No register polling occurs.
    /// An unchanged decoder sequence can publish a single CONTINUE.
    /// On backpressure retry [`Self::continue_stream`] once the instance
    /// reports [`crate::Phase::Prepared`].
    #[inline]
    pub fn drain<B: Barrier + Diag + ?Sized>(&mut self, h: &B) -> Result<Option<Notice>> {
        self.running()?;
        self.receive(h).map_err(|e| self.fail(h, e))
    }
    /// Combined polling path. Inspect the queue even if an edge was
    /// coalesced or already acknowledged.
    #[inline]
    pub fn poll<B: Barrier + Diag + ?Sized>(&mut self, h: &B) -> Result<Option<Notice>> {
        self.running()?;
        if let Some(irq) = take(&self.regs).map_err(|e| self.fail(h, e))? {
            self.on_irq(h, irq)?;
        }
        self.drain(h)
    }
    /// Wait for any command, frame, sequence or system notification.
    /// A timeout does not return ownership of queued buffers.
    pub async fn wait_next<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Notice> {
        self.running()?;
        wait::until(h, Wait::Message, self.cfg.timeouts.response, || {
            self.poll(h).transpose()
        })
        .await?
    }
    /// Await one outstanding command. Other messages are delivered
    /// immediately to `side`, preserving order and frame ownership.
    /// Cancellation leaves the token live. A timeout requires recovery.
    pub async fn wait_for<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        mut side: impl FnMut(Notice),
    ) -> Result<()> {
        self.running()?;
        if !self
            .instance(token.id())?
            .pending()
            .is_some_and(|(_, t)| t == token)
        {
            return Err(Invalid::Token.into());
        }
        let outcome = wait::until(h, Wait::Command, self.cfg.timeouts.response, || match self
            .poll(h)
        {
            Err(e) => Some(Err(e)),
            Ok(None) => None,
            Ok(Some(notice)) => match notice.event {
                Event::Complete(t, _) if token == t => Some(Ok(())),
                Event::Rejected(Some(t), error, _) if token == t => Some(Err(error)),
                _ => {
                    side(notice);
                    None
                }
            },
        })
        .await;
        outcome.map_err(|e| self.fail(h, e.into()))?
    }
    /// Submit and wait for one session operation. The side-event sink
    /// also receives intermediate buffer-unregister acknowledgements.
    pub async fn execute<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        op: Operation,
        side: impl FnMut(Notice),
    ) -> Result<()> {
        let token = self.issue(h, id, op)?;
        self.wait_for(h, token, side).await
    }
    /// Drain one packet from the separate non-interrupting debug ring.
    /// Excess bytes beyond `dst` are counted and discarded.
    pub fn debug<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        dst: &mut [u8],
    ) -> Result<Option<Diagnostic>> {
        self.running()?;
        let result = (|| {
            let Some(m) = self.transport.receive(h, &self.regs, Queue::Debug)? else {
                return Ok(None);
            };
            let Payload::Report(report) = m.payload else {
                return Err(Fault::Unexpected(m.id).into());
            };
            let mut total = 0;
            for byte in report.bytes() {
                if total < dst.len() {
                    dst[total] = byte;
                }
                total += 1;
            }
            Ok(Some(Diagnostic {
                kind: report.kind,
                timestamp: report.time,
                bytes: total.min(dst.len()),
                total,
            }))
        })();
        result.map_err(|e: Error| self.fail(h, e))
    }
    /// Copy the bounded, NUL-trimmed system failure reason. This uses
    /// shared memory only and remains available after a watchdog.
    pub fn failure_reason<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> Result<usize> {
        if self.state == crate::State::Attached {
            return Err(Invalid::State.into());
        }
        self.transport.failure(b, dst)
    }
}
