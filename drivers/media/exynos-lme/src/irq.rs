//! LME INT1 events shared by the Linux LME 2.1 interface and the
//! Google LWIS LME bank. Status and acknowledge use the live window.
use crate::{
    Bank, Controller, Fault, Invalid, Result, Wait,
    ctrl::{count, read},
    regs as r,
};
use blit::Ticket;
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, wait};
hw::flags! {
    /// Hardware status and interrupt causes.
    pub struct Events(u16) {
        /// Frame start.
        START=0,"FRAME_START";
        /// Frame end.
        END=1,"FRAME_END";
        /// Row and column comparator.
        ROW=2,"ON_ROW_COL_INFO";
        /// Corrupted stream.
        CORRUPT=3,"IRQ_CORRUPTED";
        /// Configuration transfer error.
        COREX_ERROR=4,"COREX_ERROR";
        /// Preliminary end.
        PRE_END=5,"PRE_FRAME_END";
        /// Motion engine complete.
        MOTION=6,"MVCT_DONE";
        /// COREX group 0 complete.
        COPY0=7,"COREX_END_0";
        /// COREX group 1 complete.
        COPY1=8,"COREX_END_1";
        /// Motion transport lost.
        LOST=9,"MVCT_TRS_CONN_LOST";
        /// Control-path error.
        CONTROL=10,"CTRL_ERROR";
        /// DMA client error.
        DMA=11,"DMACLIENTS_ERROR";
        /// DMA information.
        INFO=12,"DMACLIENTS_INFO";
        /// Slow ring.
        SLOW=13,"C2COM_SLOW_RING";
        /// Transport 0 flush lost.
        FLUSH0=14,"TRS0_LOST_FLUSH";
        /// Transport 1 flush lost.
        FLUSH1=15,"TRS1_LOST_FLUSH";
    }
}

impl Events {
    /// Reject control and DMA errors, corruption and lost connections.
    pub const FATAL: Self = Self::CORRUPT
        .with(Self::COREX_ERROR)
        .with(Self::LOST)
        .with(Self::CONTROL)
        .with(Self::DMA)
        .with(Self::FLUSH0)
        .with(Self::FLUSH1);
}
/// A single acknowledged interrupt snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Event bits from one masked status read.
    pub events: Events,
    /// Live frame count, allowed to wrap.
    pub counter: u32,
    /// Active shadow set.
    pub bank: Bank,
}
/// One retired frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Lease returned to the caller.
    pub ticket: Ticket,
    /// Counter captured with frame end.
    pub counter: u32,
    /// Accumulated events.
    pub events: Events,
}
/// Independent hard-IRQ view.
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge without waiting.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.0)
    }
}
fn take(m: &impl Mmio) -> Result<Option<Irq>> {
    let raw = read(m, r::INT_STATUS)? & 0xffff;
    if raw == 0 {
        return Ok(None);
    }
    let counter = count(m)?;
    let bank = Bank::from_raw(read(m, r::ACTIVE)?).ok_or(Invalid::Event)?;
    m.write(r::INT_CLEAR, raw);
    Ok(Some(Irq {
        events: Events(raw as u16),
        counter,
        bank,
    }))
}
impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Clone only the MMIO handle for a separate interrupt task.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }
    /// Deliver one acknowledged snapshot to the serialized owner.
    /// Fatal conditions take priority over simultaneous frame end.
    #[inline]
    pub fn on_irq<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        irq: Irq,
    ) -> Result<Option<Completion>> {
        self.running()?;
        if irq.events.is_empty() {
            return Err(Invalid::Event.into());
        }
        self.events |= irq.events;
        if self.events.intersects(Events::FATAL) {
            return Err(self.fail(h, Fault::Interrupt(self.events.0).into()));
        }
        if !irq.events.intersects(Events::END) {
            return Ok(None);
        }
        let ticket = self.pending().ok_or(Invalid::Event)?;
        if irq.counter != self.expected || irq.bank != self.cfg.bank {
            return Err(self.fail(h, Fault::Identity(irq.counter).into()));
        }
        self.pool
            .complete(h, ticket)
            .map_err(|_| self.fail(h, Fault::Ownership.into()))?;
        Ok(Some(Completion {
            ticket,
            counter: irq.counter,
            events: self.events,
        }))
    }
    /// Poll and retire at most one completed job.
    #[inline]
    pub fn poll<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.running()?;
        let irq = take(&self.regs).map_err(|e| self.fail(h, e))?;
        match irq {
            None => Ok(None),
            Some(v) => self.on_irq(h, v),
        }
    }
    /// Poll for a matching frame end. Timeout and cancellation preserve
    /// the pending lease, including both history surfaces.
    pub async fn wait<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        self.running()?;
        self.pending().ok_or(Invalid::Event)?;
        wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            self.poll(h).transpose()
        })
        .await?
    }
}
