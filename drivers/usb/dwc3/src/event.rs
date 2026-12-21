//! The event buffer (databook 6.2.8, `struct dwc3_event_buffer`): a ring of
//! 32-bit events the controller writes into caller memory, with the
//! `GEVNTCOUNT` handshake. The controller adds the bytes it wrote to
//! `GEVNTCOUNT`; the driver reads that many bytes from its position and
//! writes the number it consumed back, which the controller subtracts.
//!
//! Linux splits this between a hard interrupt (`dwc3_check_event_buf()`:
//! read the count, mask `GEVNTSIZ.INTMASK`, copy the events to a cache,
//! write the count back) and a thread (`dwc3_process_event_buf()`: handle
//! the cached events, unmask). The copy exists only because the two run
//! under different locks. Here:
//!
//! * [`IrqHandle::take_irq`] (interrupt context, no `hal`, no memory):
//!   read the count, mask the interrupt, say whether there is work;
//! * [`EventBuffer::batch`] (the context that owns the buffer): read the
//!   count again, sync and fence, and hand out the events in place;
//!   dropping the [`Batch`] writes back what was consumed, unmasks, and
//!   re-arms interrupt moderation. Events not taken stay for the next
//!   batch.

use hw::{Barrier, DmaBuffer, Fence, Mmio};

use crate::error::{Error, Fault, Invalid, Result};
use crate::regs::{
    DEV_IMOD, DSTS, Dsts, GEVNTADRHI, GEVNTADRLO, GEVNTCOUNT, GEVNTSIZ, Gevntcount, Gevntsiz,
};
use crate::wire::event::Event;

/// `DWC3_GEVNTCOUNT_MASK`.
pub const COUNT_MASK: u32 = 0xfffc;

/// What an interrupt was (`dwc3_check_event_buf()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// No events (`IRQ_NONE`): a shared line, or already drained.
    NotOurs,
    /// Events are pending; the interrupt is now masked until the next
    /// [`Batch`] is dropped. Hand this to the buffer's owner.
    Events,
    /// The interrupt was already masked: a batch is being handled
    /// (`DWC3_EVENT_PENDING`, `IRQ_HANDLED`).
    Handling,
    /// `GEVNTCOUNT` exceeded the buffer: "the driver and controller are
    /// out of sync on which event has been consumed". The count was
    /// written back to clear the source; the core needs re-initialising
    /// (`dwc3_schedule_err_recovery()`).
    Overflow {
        /// The bogus count.
        count: u32,
    },
    /// `GEVNTCOUNT` read all ones: the controller is gone.
    Gone,
}

/// The interrupt handler's handle: event buffer 0's registers over the
/// caller's register handle, and the buffer length. `Clone`, plain data, no
/// `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    len: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read the event count and mask the interrupt if there is work
    /// (`dwc3_check_event_buf()` without the copy).
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let c: Gevntcount = self.regs.read(GEVNTCOUNT);
        if c.is_all_ones() {
            return Irq::Gone;
        }
        let count = c.0 & COUNT_MASK;
        if count == 0 {
            return Irq::NotOurs;
        }
        if count > self.len {
            self.regs.write(GEVNTCOUNT, Gevntcount(count));
            return Irq::Overflow { count };
        }
        let s: Gevntsiz = self.regs.read(GEVNTSIZ);
        if s.is_set(Gevntsiz::INTMASK) {
            return Irq::Handling;
        }
        self.regs.write(
            GEVNTSIZ,
            Gevntsiz(0)
                .with(Gevntsiz::INTMASK, 1)
                .with(Gevntsiz::SIZE, self.len),
        );
        Irq::Events
    }
}

/// Event buffer 0: its registers, the caller's memory, and the read
/// position (`lpos`). Owned by whoever handles events.
#[derive(Debug)]
pub struct EventBuffer<M, D> {
    regs: M,
    buf: D,
    len: u32,
    lpos: u32,
    imod: u16,
}

impl<M: Mmio, D: DmaBuffer> EventBuffer<M, D> {
    /// An event buffer over `buf` (Linux allocates
    /// [`EVENT_BUFFERS_SIZE`](crate::regs::EVENT_BUFFERS_SIZE) bytes; any
    /// multiple of 4 from 16 to 65532 works), with the core's interrupt
    /// moderation interval (`Detected::imod_interval`, 0 for none).
    /// Touches nothing.
    pub fn new(regs: M, buf: D, imod_interval: u16) -> Result<Self> {
        let len = buf.len();
        if len < 16 {
            return Err(Invalid::BufferTooSmall {
                need: 16,
                have: len,
            }
            .into());
        }
        if !len.is_multiple_of(4) || len > COUNT_MASK as usize || !buf.bus_addr().is_aligned(4) {
            return Err(Invalid::BufferMisaligned { align: 4 }.into());
        }
        if !crate::wire::hwparams::dma_fits(u64::MAX, buf.bus_addr().0, len as u32) {
            return Err(Invalid::DmaRange.into());
        }
        Ok(Self {
            regs,
            buf,
            len: len as u32,
            lpos: 0,
            imod: imod_interval,
        })
    }

    /// The interrupt handler's handle over `regs` (a handle to the same
    /// register block).
    #[must_use]
    pub fn irq_handle<M2: Mmio>(&self, regs: M2) -> IrqHandle<M2> {
        IrqHandle {
            regs,
            len: self.len,
        }
    }

    /// The buffer length in bytes.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.len
    }
    /// Never empty (at least 16 bytes).
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }
    /// The read position.
    #[must_use]
    pub const fn position(&self) -> u32 {
        self.lpos
    }

    pub(crate) fn segment(&self) -> hw::Segment {
        hw::Segment::new(self.buf.bus_addr(), self.len)
    }

    pub(crate) fn validate(&self, hw: &crate::wire::hwparams::HwParams) -> Result<()> {
        if !hw.can_dma(self.buf.bus_addr().0, self.len) {
            return Err(Invalid::DmaRange.into());
        }
        Ok(())
    }

    /// `dwc3_event_buffers_setup()`: point the controller at the buffer,
    /// unmasked, and clear stale events by writing the count back.
    pub fn program(&mut self) -> Result<()> {
        self.configure(
            self.buf.bus_addr().0,
            Gevntsiz(0).with(Gevntsiz::SIZE, self.len),
        )
    }

    /// `dwc3_event_buffers_cleanup()`: detach the buffer (address 0,
    /// interrupt masked, size 0), only once the device controller has
    /// halted ("Exynos platforms may not be able to access event buffer if
    /// the controller failed to halt").
    pub fn cleanup(&mut self) -> Result<()> {
        let s: Dsts = self.regs.read(DSTS);
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        if !s.is_set(Dsts::DEVCTRLHLT) {
            return Ok(());
        }
        self.configure(0, Gevntsiz(0).with(Gevntsiz::INTMASK, 1))
    }

    // A posted write can be lost even when a later count read succeeds.
    // Do not hand the role over with a partial DMA address or stale mask.
    fn configure(&mut self, address: u64, size: Gevntsiz) -> Result<()> {
        self.regs.write(GEVNTADRLO, address as u32);
        self.regs.write(GEVNTADRHI, (address >> 32) as u32);
        self.regs.write(GEVNTSIZ, size);
        let count = self.regs.read(GEVNTCOUNT);
        if count.is_all_ones() {
            return Err(Error::Gone);
        }
        self.regs.write(GEVNTCOUNT, count);
        let lo = self.regs.read(GEVNTADRLO);
        let hi = self.regs.read(GEVNTADRHI);
        let readback = self.regs.read(GEVNTSIZ);
        if lo == u32::MAX || readback.is_all_ones() {
            return Err(Error::Gone);
        }
        if lo != address as u32
            || hi != (address >> 32) as u32
            || readback.get(Gevntsiz::SIZE) != size.get(Gevntsiz::SIZE)
            || readback.is_set(Gevntsiz::INTMASK) != size.is_set(Gevntsiz::INTMASK)
        {
            return Err(Fault::Protocol.into());
        }
        self.lpos = 0;
        Ok(())
    }

    /// Bytes of events waiting (`GEVNTCOUNT`), for a caller that polls.
    pub fn pending(&self) -> Result<u32> {
        let c: Gevntcount = self.regs.read(GEVNTCOUNT);
        if c.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(c.0 & COUNT_MASK)
        }
    }

    /// The events waiting now, in order. Reads `GEVNTCOUNT`, syncs the
    /// written range for the CPU and fences (`rmb()`), then reads each
    /// entry in place. Dropping the batch writes back what was consumed,
    /// unmasks the interrupt and re-arms moderation
    /// (`dwc3_process_event_buf()`'s tail). A count beyond the buffer is
    /// written back and reported as [`Fault::EventCount`].
    pub fn batch<'a, B: Barrier + ?Sized>(&'a mut self, hal: &B) -> Result<Batch<'a, M, D>> {
        let c: Gevntcount = self.regs.read(GEVNTCOUNT);
        if c.is_all_ones() {
            return Err(Error::Gone);
        }
        let count = c.0 & COUNT_MASK;
        if count > self.len {
            self.regs.write(GEVNTCOUNT, Gevntcount(count));
            return Err(Fault::EventCount {
                count,
                len: self.len,
            }
            .into());
        }
        if count > 0 {
            // The count is the ownership check: order the entry reads
            // after it (each entry is synced as it is read, since handling
            // one may make the controller write the next).
            hal.fence(Fence::DmaRead);
        }
        Ok(Batch {
            ev: self,
            left: count,
            consumed: 0,
        })
    }

    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// Events read from the buffer, handed out in order. Dropping it writes
/// back the bytes consumed and unmasks the interrupt.
#[derive(Debug)]
pub struct Batch<'a, M: Mmio, D: DmaBuffer> {
    ev: &'a mut EventBuffer<M, D>,
    left: u32,
    consumed: u32,
}

impl<M: Mmio, D: DmaBuffer> Batch<'_, M, D> {
    /// Events not yet taken.
    #[must_use]
    pub const fn remaining(&self) -> u32 {
        self.left / 4
    }
}

impl<M: Mmio, D: DmaBuffer> Iterator for Batch<'_, M, D> {
    type Item = Event;

    #[inline]
    fn next(&mut self) -> Option<Event> {
        if self.left == 0 {
            return None;
        }
        self.ev.buf.sync_for_cpu(self.ev.lpos as usize, 4);
        let raw = self.ev.buf.read_u32_le(self.ev.lpos as usize);
        // "we wrap around correctly to the next entry as almost all
        // entries are 4 bytes in size"
        self.ev.lpos = (self.ev.lpos + 4) % self.ev.len;
        self.left -= 4;
        self.consumed += 4;
        Some(Event::decode(raw))
    }
}

impl<M: Mmio, D: DmaBuffer> Drop for Batch<'_, M, D> {
    fn drop(&mut self) {
        let r = &self.ev.regs;
        if self.consumed > 0 {
            r.write(GEVNTCOUNT, Gevntcount(self.consumed));
        }
        r.write(GEVNTSIZ, Gevntsiz(0).with(Gevntsiz::SIZE, self.ev.len));
        if self.ev.imod != 0 {
            r.write(GEVNTCOUNT, Gevntcount(0).with(Gevntcount::EHB, 1));
            r.write(DEV_IMOD, u32::from(self.ev.imod));
        }
    }
}
