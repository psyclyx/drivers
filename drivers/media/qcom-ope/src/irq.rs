//! TOP and bus latches. Linux `cam_ope_top_isr`,
//! `cam_ope_bus_rd_isr` and `cam_ope_bus_wr_isr`.
use crate::{Controller, Error, Fault, Pp, Result, State, ctrl::read, regs as r};
use hw::{Diag, Mmio, Reg, dma::memory::Memory};
hw::flags! {
    /// Processing interrupt status.
    pub struct TopIrq(u32) {
        /// TOP reset done.
        RESET=0,"RESET";
        /// Write engine done.
        WRITE=1,"WRITE";
        /// Fetch engine done.
        FETCH=2,"FETCH";
        /// Processing violation.
        VIOLATION=3,"VIOLATION";
        /// Idle.
        IDLE=4,"IDLE";
    }
}

hw::flags! {
    /// Input bus interrupt status.
    pub struct ReadIrq(u32) {
        /// Input reset complete.
        RESET=0,"RESET";
        /// Register update.
        RUP=1,"RUP";
        /// Read master zero done.
        DONE0=2,"DONE0";
        /// Read master one done.
        DONE1=3,"DONE1";
        /// Master zero violation.
        VIOLATION0=12,"VIOLATION0";
        /// Master one violation.
        VIOLATION1=13,"VIOLATION1";
        /// Master zero error interrupt.
        ERROR0=16,"ERROR0";
        /// Master one error interrupt.
        ERROR1=17,"ERROR1";
    }
}

hw::flags! {
    /// Output bus interrupt status.
    pub struct WriteIrq(u32) {
        /// Composite register update.
        RUP=0,"RUP";
        /// Composite buffer done.
        DONE=8,"DONE";
        /// Consistency violation.
        CONSISTENCY=28,"CONSISTENCY";
        /// Write bus violation.
        VIOLATION=30,"VIOLATION";
        /// Image size violation.
        SIZE=31,"SIZE";
    }
}

impl TopIrq {
    /// Hardware reset and transfer interrupt mask.
    pub const MASK: u32 = 0xf;
    /// Both phases must complete before direct DMA returns to the owner.
    pub const DATA: u32 = 6;
}
impl ReadIrq {
    /// Linux programs the upper error bits and reset completion.
    pub const MASK: u32 = 0x0003_0001;
    /// Check both the error bits in the enable word and the lower
    /// violation bits in the Linux read ISR status test.
    pub const ERRORS: u32 = 0x0003_3000;
}
impl WriteIrq {
    /// Consistency, image size and write bus faults.
    pub const ERRORS: u32 = 0xd000_0000;
}

/// Complete fault snapshot before W1C acknowledgment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Processing engine status.
    pub top: TopIrq,
    /// Fetch engine status.
    pub read: ReadIrq,
    /// Write engine status.
    pub write: WriteIrq,
    /// Extra write interrupt bank.
    pub write1: u32,
    /// TOP violation status, if reported.
    pub top_fault: u32,
    /// Write violation status, if reported.
    pub write_fault: u32,
    /// Output size violation status, if reported.
    pub size_fault: u32,
    /// Processor status words captured on a TOP violation.
    pub processors: [u32; Pp::COUNT],
}
impl Irq {
    /// Fatal bus errors and unexpected resets take precedence over
    /// completion bits in the same snapshot.
    #[inline]
    #[must_use]
    pub const fn fault(&self) -> Option<Fault> {
        if self.top.0 & 9 != 0 {
            return Some(Fault::Top(self.top_fault));
        }
        if self.read.0 & (ReadIrq::ERRORS | 1) != 0 {
            return Some(Fault::Read(self.read.0));
        }
        if self.write.0 & WriteIrq::ERRORS != 0 {
            return Some(Fault::Write(self.write.0));
        }
        None
    }
}
/// Shared access to the latches during normal operation.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Capture status and issue interrupt clear commands, without waiting.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

#[inline]
fn ack(m: &impl Mmio, status: u32, clear: Reg<u32>, cmd: Reg<u32>) {
    if status != 0 {
        m.write(clear, status);
        m.write(cmd, 1);
    }
}

#[inline]
pub(crate) fn take(m: &impl Mmio) -> Result<Irq> {
    let top = TopIrq(read(m, r::TOP_STATUS)?);
    let rd = ReadIrq(read(m, r::RD_STATUS)?);
    let write = WriteIrq(read(m, r::WR_STATUS)?);
    let write1 = read(m, r::WR_STATUS.at(1, 4))?;
    let mut irq = Irq {
        top,
        read: rd,
        write,
        write1,
        top_fault: 0,
        write_fault: 0,
        size_fault: 0,
        processors: [0; Pp::COUNT],
    };
    if top.intersects(TopIrq::VIOLATION) {
        irq.top_fault = m.read(r::TOP_VIOLATION);
        for (i, v) in irq.processors.iter_mut().enumerate() {
            if let Some(offset) = Pp::status(i as u8) {
                *v = m.read(r::PP_BANK.at(offset as usize / 4, 4));
            }
        }
    }
    if write.intersects(WriteIrq::VIOLATION) {
        irq.write_fault = m.read(r::WR_VIOLATION);
    }
    if write.intersects(WriteIrq::SIZE) {
        irq.size_fault = m.read(r::WR_SIZE_VIOLATION);
    }
    if irq.fault().is_some() {
        read(m, r::TOP_VERSION)?;
    }
    ack(m, top.0, r::TOP_CLEAR, r::TOP_CMD);
    ack(m, rd.0, r::RD_CLEAR, r::RD_CMD);
    if write.0 != 0 || write1 != 0 {
        m.write(r::WR_CLEAR, write.0);
        m.write(r::WR_CLEAR.at(1, 4), write1);
        m.write(r::WR_CMD, 1);
    }
    Ok(irq)
}

impl<M: Mmio, D: Memory, O: Memory> Controller<M, D, O> {
    /// Dedicated mapping for hard IRQ use.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }

    /// Handle a snapshot in order. The CDM path waits for a separate
    /// final idle event even if both direct completion bits were seen.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Result<Irq>) -> Result<Irq> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        let irq = irq.map_err(|e| self.fail(h, e))?;
        self.ready()?;
        if let Some(fault) = irq.fault() {
            self.last = Some(irq);
            return Err(self.fail(h, fault.into()));
        }
        if self.job.is_some() && !self.dispatching {
            self.direct |= irq.top.0 & TopIrq::DATA;
            if self.direct == TopIrq::DATA {
                self.done = true;
            }
        }
        Ok(irq)
    }

    /// Read and acknowledge a snapshot on the serialized owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Irq> {
        self.ready()?;
        self.on_irq(h, take(&self.regs))
    }
}
