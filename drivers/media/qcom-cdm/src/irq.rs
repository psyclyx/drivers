//! Context IRQ dispatch and coalesced tag retirement. Linux
//! `cam_hw_cdm_irq` and `cam_hw_cdm_work`.
use crate::{Controller, Error, Fault, Fifo, Result, Status, ctrl::read, regs as r};
use hw::{Diag, DmaBuffer, Mmio};

/// Raw acknowledgment snapshot, transferable to the queue owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    bits: [Status; 4],
    data: u32,
}
impl Irq {
    /// Events for one FIFO.
    #[must_use]
    #[inline]
    pub const fn status(self, fifo: Fifo) -> Status {
        self.bits[fifo as usize]
    }
    /// Most recent inline tag when this FIFO raised an inline event.
    #[must_use]
    #[inline]
    pub fn tag(self, fifo: Fifo) -> Option<u8> {
        self.status(fifo)
            .intersects(Status::INLINE)
            .then_some(fifo.tag(self.data))
    }
    /// Whether no FIFO reported an event.
    #[must_use]
    #[inline]
    pub fn is_empty(self) -> bool {
        self.bits.iter().all(|s| s.is_empty())
    }
}

/// Number of newly retired lists by FIFO.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Retired(pub [u16; 4]);

/// Cloned mapping for the IRQ entry point.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read all signaled banks, stage W1Cs and commit via context zero.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

#[inline]
fn take(m: &impl Mmio) -> Result<Irq> {
    let mut irq = Irq {
        bits: [Status(0); 4],
        data: 0,
    };
    let summary = read(m, r::IRQ_CONTEXT_STATUS)?;
    if summary == 0 {
        return Ok(irq);
    }
    let mut inline = false;
    for f in Fifo::ALL {
        if summary & f.bit() != 0 {
            let status = Status(read(m, f.reg(r::IRQ_STATUS))?);
            m.write(f.reg(r::IRQ_CLEAR), status.0);
            irq.bits[f as usize] = status;
            inline |= status.intersects(Status::INLINE);
        }
    }
    m.write(r::IRQ_CLEAR_CMD, 1);
    if inline {
        irq.data = m.read(r::USR_DATA);
        // Four full-width tags can legitimately fill every bit.
        if irq.data == u32::MAX {
            read(m, r::HW_VERSION)?;
        }
    }
    Ok(irq)
}

/// Diagnostic snapshot of the active list, bus and instruction faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Diagnosis {
    /// Current list address and length/status.
    pub active: [u32; 2],
    /// Last AHB address and value.
    pub last: [u32; 2],
    /// Faulting AHB address and value.
    pub error: [u32; 2],
    /// Invalid command list address and instruction word.
    pub invalid: [u32; 2],
    /// Event wait and both composite wait words.
    pub waits: [u32; 3],
    /// Last three fetched command words.
    pub words: [u32; 3],
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Clone the mapping for hard IRQ context. Serialize snapshot delivery
    /// with reset and discard snapshots from previous controller generations.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }
    /// Retire the completed prefix of each signaled FIFO. A fault pauses
    /// the entire engine until the owner explicitly recovers or stops it.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<Retired> {
        self.ready()?;
        let mut queues = self.queues;
        let mut result = Retired::default();
        for f in Fifo::ALL {
            let s = irq.status(f);
            if s.intersects(Status::ERRORS | Status::RESET) {
                return Err(self.fail(
                    h,
                    Fault::Interrupt {
                        fifo: f as u8,
                        status: s.0,
                    }
                    .into(),
                ));
            }
            if let Some(tag) = irq.tag(f) {
                let n = queues[f as usize]
                    .retire(f, tag)
                    .map_err(|e| self.fail(h, e))?;
                result.0[f as usize] = n;
            }
        }
        self.queues = queues;
        Ok(result)
    }
    /// Owner-polled alternative to a split IRQ handler.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Retired> {
        self.ready()?;
        let irq = take(&self.regs).map_err(|e| self.fail(h, e))?;
        self.on_irq(h, irq)
    }
    /// Sample diagnostic registers while powered. Command data may be
    /// all ones, so a trailing revision read detects disconnection.
    pub fn diagnosis(&self) -> Result<Diagnosis> {
        if self.state() == crate::State::Gone {
            return Err(Error::Gone);
        }
        let m = &self.regs;
        let d = Diagnosis {
            active: [m.read(r::CURRENT_BL_BASE), m.read(r::CURRENT_BL_LEN)],
            last: [m.read(r::LAST_AHB_ADDR), m.read(r::LAST_AHB_DATA)],
            error: [m.read(r::LAST_AHB_ERR_ADDR), m.read(r::LAST_AHB_ERR_DATA)],
            invalid: [m.read(r::ICL_INV_BL_ADDR), m.read(r::ICL_INV_DATA)],
            waits: [
                m.read(r::WAIT_STATUS),
                m.read(r::COMP_WAIT_STATUS),
                m.read(r::COMP_WAIT_STATUS.at(1, 4)),
            ],
            words: core::array::from_fn(|i| m.read(r::ICL_LAST_DATA.at(i, 4))),
        };
        read(m, r::HW_VERSION)?;
        Ok(d)
    }
}
