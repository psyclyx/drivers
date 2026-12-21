//! Masked IRQ sampling and owner-side completion. Linux
//! `pcc_get_int_status` and `_get_cmdq_frame_id`.
use crate::{Controller, Error, Fault, Frame, Invalid, Masks, Result, Wait, ctrl::read, regs as r};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Reg, wait};

pub(crate) struct Bank {
    pub enable: Reg<u32>,
    status: Reg<u32>,
    pub clear: Reg<u32>,
}
pub(crate) const BANKS: [Bank; 3] = [
    Bank {
        enable: r::INT_REQ_INT0_ENABLE,
        status: r::INT_REQ_INT0_STATUS,
        clear: r::INT_REQ_INT0_CLEAR,
    },
    Bank {
        enable: r::INT_REQ_INT1_ENABLE,
        status: r::INT_REQ_INT1_STATUS,
        clear: r::INT_REQ_INT1_CLEAR,
    },
    Bank {
        enable: r::CMDQ_INT_ENABLE,
        status: r::CMDQ_INT_STATUS,
        clear: r::CMDQ_INT_CLEAR,
    },
];

/// Captured command and event sources. Apply each snapshot once and
/// flush the IRQ delivery path before reset or power-off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Device-reported current frame.
    pub frame: u16,
    /// Three owned banks.
    pub events: Masks,
}

/// Released image and all interrupts observed for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Entire frame or indexed burst.
    pub frame: Frame,
    /// Combined enabled sources.
    pub events: Masks,
}

/// Clonable top-half capability. Does not hold DMA storage.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
    masks: Masks,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture and acknowledge the owned bits of each bank.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs, self.masks)
    }
}
#[inline]
fn take(m: &impl Mmio, enabled: Masks) -> Result<Option<Irq>> {
    let mut causes = [0; 3];
    for (i, mask) in enabled.banks().into_iter().enumerate() {
        if mask != 0 {
            causes[i] = m.read(BANKS[i].status) & mask;
        }
    }
    let events = Masks {
        pipeline: causes[0],
        auxiliary: causes[1],
        command: causes[2] as u8,
    };
    // Consecutive frames with ID 0xffff produce a valid all-ones word.
    // Check presence through the IP version instead.
    if events.empty() {
        read(m, r::IP_VERSION)?;
        return Ok(None);
    }
    let frame = (m.read(r::CMDQ_FRAME_ID) >> 16) as u16;
    for (i, v) in causes.into_iter().enumerate() {
        if v != 0 {
            m.write(BANKS[i].clear, v);
        }
    }
    read(m, r::IP_VERSION)?;
    Ok(Some(Irq { frame, events }))
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Use one serialized top half while powered.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            masks: self.cfg.enabled,
        }
    }
    /// Merge the event and release ownership only at a clean final
    /// frame end. Fatal sources take precedence over simultaneous success.
    #[inline]
    pub fn on_irq<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        irq: Irq,
    ) -> Result<Option<Completion>> {
        self.running()?;
        if irq.events.empty() || irq.events.intersection(self.cfg.enabled) != irq.events {
            return Err(Invalid::Identity.into());
        }
        self.events.insert(irq.events);
        if !self.events.intersection(self.cfg.fatal).empty() {
            return Err(self.fail(h, Fault::Interrupt(self.events).into()));
        }
        if irq.events.pipeline & r::FRAME_END == 0 {
            return Ok(None);
        }
        let frame = self.pending.ok_or(Invalid::Identity)?;
        if irq.frame != frame.id {
            return Err(self.fail(h, Fault::Frame(irq.frame).into()));
        }
        h.fence(Fence::DmaRead);
        self.pending = None;
        Ok(Some(Completion {
            frame,
            events: self.events,
        }))
    }
    /// Capture and apply pending interrupts inline. Do not mix polling
    /// with an independent reader of the same IRQ status words.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.running()?;
        match take(&self.regs, self.cfg.enabled) {
            Ok(Some(irq)) => self.on_irq(h, irq),
            Ok(None) => Ok(None),
            Err(Error::Gone) => Err(self.fail(h, Error::Gone)),
            Err(e) => Err(e),
        }
    }
    /// Poll through completion. A timeout retains the active frame.
    pub async fn wait<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        self.running()?;
        self.pending.ok_or(Invalid::Identity)?;
        wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            self.poll(h).transpose()
        })
        .await?
    }
}
