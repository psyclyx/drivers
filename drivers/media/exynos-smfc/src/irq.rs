//! Acknowledgement and DMA ownership on completion.
//! linux: smfc-dev.c interrupt handler and smfc-regs.c smfc_hwstatus_okay.

use crate::{Completion, Controller, Error, Invalid, Result, State, ctrl::read, regs as r};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio};

/// One masked hardware interrupt, including both status banks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Primary status.
    pub main: u32,
    /// Secondary status, zero on single-codec revisions.
    pub secondary: u32,
    /// Primary stream size register.
    pub bytes: u32,
    /// Secondary stream size register.
    pub secondary_bytes: u32,
}

/// Independent interrupt context. The owner consumes each snapshot once.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
    dual: bool,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture completion lengths before disabling the interrupt and
    /// clearing the mode. Empty polls leave an active engine untouched.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs, self.dual)
    }
}

fn take(m: &impl Mmio, dual: bool) -> Result<Option<Irq>> {
    let ctrl = read(m, r::MAIN_CNTL)?;
    if ctrl & r::INTERRUPT == 0 {
        return Ok(None);
    }
    let main = read(m, r::MAIN_INT_STATUS)?;
    let secondary = if dual { read(m, r::SEC_INT_STATUS)? } else { 0 };
    if main == 0 && secondary == 0 {
        return Ok(None);
    }
    let bytes = read(m, r::MAIN_STREAM_SIZE)?;
    let secondary_bytes = if dual {
        read(m, r::SEC_STREAM_SIZE)?
    } else {
        0
    };
    let disabled = ctrl & !r::INTERRUPT;
    m.write(r::MAIN_CNTL, disabled);
    m.write(
        r::MAIN_CNTL,
        disabled & !(r::CODECON_MASK | r::BTB | r::HWFC),
    );
    // Complete posted mask and mode writes before releasing a lease.
    read(m, r::MAIN_CNTL)?;
    Ok(Some(Irq {
        main,
        secondary,
        bytes,
        secondary_bytes,
    }))
}

impl<M: Mmio, D: DmaBuffer, O: DmaBuffer> Controller<M, D, O> {
    /// Clone the register view needed for hard IRQ work.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            dual: self.cfg.variant.dual(),
        }
    }

    /// Apply a snapshot, validate both lengths and return ownership to
    /// the CPU after a successful completion. A fault retains the lease.
    #[inline]
    pub fn on_irq<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        event: Result<Option<Irq>>,
    ) -> Result<Option<Completion>> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        let event = event.map_err(|e| self.fail(h, e))?;
        self.ready()?;
        let Some(irq) = event else {
            return Ok(self.result);
        };
        if self.result.is_some() {
            return Err(Invalid::Job.into());
        }
        let job = self.job.ok_or(Invalid::Job)?;
        let completion = job.finish(irq).map_err(|e| {
            self.last = Some(irq);
            self.fail(h, e)
        })?;
        h.fence(Fence::DmaRead);
        self.input.sync_for_cpu(0, self.input.len());
        self.output.sync_for_cpu(0, self.output.len());
        self.result = Some(completion);
        Ok(self.result)
    }

    /// Synchronous completion check for the polling owner.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.ready()?;
        self.on_irq(h, take(&self.regs, self.cfg.variant.dual()))
    }
}
