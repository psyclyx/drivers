//! Dedicated event ring for an external consumer.
use super::{
    Barrier, DmaBuffer, Erdp, Error, EventRing, Fence, Iman, Interrupter, InterrupterRegs as Ir,
    Invalid, Mmio, Quirks, Result, Trb, Window,
};
use crate::{
    Controller, Fault,
    regs::{USBSTS, Usbsts},
};
use hw::Segment;

/// A single-segment secondary event ring for an external transfer engine.
/// Keep the event ring and ERST pinned until [`Self::stop`] succeeds.
/// The external consumer owns event polling, ERDP updates and interrupt
/// acknowledgement from [`Self::start`] until it is quiescent.
#[derive(Debug)]
pub struct Secondary<M, D> {
    op: Window<M>,
    intr: Interrupter<M, D>,
    index: u16,
    hi_lo: bool,
    active: bool,
}

impl<M: Mmio> Controller<M> {
    /// Prepare a secondary interrupter on another handle to this BAR.
    /// The hardware slot must be reserved exclusively by the caller.
    /// linux: `xhci-mem.c xhci_sec_event_ring_setup`.
    pub fn secondary<M2: Mmio + Clone, D: DmaBuffer>(
        &self,
        mmio: M2,
        index: u16,
        ring: EventRing<D>,
        erst: D,
    ) -> Result<Secondary<M2, D>> {
        if index == 0 || index >= self.capabilities().max_interrupters() {
            return Err(Invalid::Interrupter(index).into());
        }
        let base = ring.buffer().bus_addr().0;
        let len = ring.buffer().len() as u64;
        if ring.segments() != 1
            || base == 0
            || base % 65536 + len > 65536
            || (!self.ac64() && (base >> 32 != 0 || erst.bus_addr().0 >> 32 != 0))
        {
            return Err(Invalid::RingGeometry {
                trbs_per_segment: ring.per_segment(),
            }
            .into());
        }
        let op = Window::new(mmio.clone(), self.capabilities().op_base());
        let intr = Interrupter::new(
            self.interrupter_window(mmio, index),
            ring,
            erst,
            self.quirks(),
        )?;
        Ok(Secondary {
            op,
            intr,
            index,
            hi_lo: self.quirks().contains(Quirks::WRITE_64_HI_LO),
            active: false,
        })
    }
}

impl<M: Mmio, D: DmaBuffer> Secondary<M, D> {
    /// Hardware interrupter number for the remote engine's TRBs.
    #[must_use]
    pub const fn index(&self) -> u16 {
        self.index
    }

    /// The host may use this ring until a successful stop or reset.
    #[must_use]
    pub const fn active(&self) -> bool {
        self.active
    }

    /// Contiguous, controller-visible event ring.
    #[must_use]
    pub fn segment(&self) -> Segment {
        let buf = self.intr.ring.buffer();
        Segment::new(buf.bus_addr(), buf.len() as u32)
    }

    fn iman(&self) -> Result<Iman> {
        let v = self.intr.regs.read(Ir::IMAN);
        if v.0 == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }

    /// Publish the ERST and enable interrupt delivery if requested.
    /// On a failed readback `active()` stays true so that the owner can
    /// finish cleanup before freeing any memory.
    pub fn start(&mut self, h: &(impl Barrier + ?Sized), enable_irq: bool) -> Result<Segment> {
        if self.active {
            return Err(Invalid::Busy.into());
        }
        let sts = self.op.read(USBSTS);
        if sts.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if sts.is_set(Usbsts::HCH) || sts.is_set(Usbsts::CNR) {
            return Err(Invalid::Halted.into());
        }
        if self.iman()?.is_set(Iman::IE) || self.intr.regs.read(Ir::ERSTSZ) & Ir::ERSTSZ_MASK != 0 {
            self.iman()?;
            return Err(Invalid::Busy.into());
        }
        self.intr.reset();
        self.active = true;
        self.intr.program(h, self.hi_lo);
        if enable_irq {
            self.intr.set_enabled(true)?;
        }
        let size = self.intr.regs.read(Ir::ERSTSZ) & Ir::ERSTSZ_MASK;
        let base = self.intr.regs.read(Ir::ERSTBA) & Ir::ERSTBA_MASK;
        let dequeue = self.intr.regs.read(Ir::ERDP).0 & Erdp::PTR_MASK;
        if self.iman()?.is_set(Iman::IE) != enable_irq
            || size != 1
            || base != self.intr.erst.bus_addr().0
            || dequeue != self.segment().addr.0
        {
            return Err(Fault::Protocol.into());
        }
        Ok(self.segment())
    }

    // linux: xhci_handle_sec_intr_events(). The external consumer may
    // have moved ERDP. Infer its cycle from the current TRB and inspect
    // at most one revolution, even with a corrupt ring.
    fn drain(&self, h: &(impl Barrier + ?Sized), dequeue: u64) {
        let ring = self.intr.ring();
        let buf = ring.buffer();
        let Some(offset) = dequeue.checked_sub(buf.bus_addr().0) else {
            return;
        };
        if offset >= buf.len() as u64 {
            return;
        }
        let mut cursor = offset as usize;
        buf.sync_for_cpu(0, buf.len());
        h.fence(Fence::DmaRead);
        let mut cycle = buf.read_u32_le(cursor + 12) & 1;
        for _ in 0..ring.per_segment() {
            cursor += Trb::SIZE;
            if cursor == buf.len() {
                cursor = 0;
                cycle ^= 1;
            }
            if buf.read_u32_le(cursor + 12) & 1 != cycle {
                break;
            }
        }
        self.intr
            .regs
            .write(Ir::ERDP, Erdp(buf.bus_addr_at(cursor).0).with(Erdp::EHB, 1));
    }

    /// Stop after all transfer producers and the remote consumer have
    /// quiesced. Acknowledge pending events before removing the table.
    /// linux: `xhci-mem.c sec_event_ring_cleanup`.
    pub fn stop(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if !self.active {
            return Ok(());
        }
        self.intr.set_enabled(false)?;
        let iman = self.iman()?;
        if iman.is_set(Iman::IE) {
            return Err(Fault::Protocol.into());
        }
        if iman.is_set(Iman::IP) {
            self.intr.regs.write(Ir::IMAN, iman);
        }
        let dequeue = self.intr.regs.read(Ir::ERDP);
        if dequeue.0 == u64::MAX {
            return Err(Error::Gone);
        }
        self.drain(h, dequeue.0 & Erdp::PTR_MASK);
        let regs = &self.intr.regs;
        regs.write(Ir::ERSTSZ, 0);
        if self.hi_lo {
            regs.write32(Ir::ERSTBA.offset + 4, 0);
            regs.write32(Ir::ERSTBA.offset, 0);
        } else {
            regs.write(Ir::ERSTBA, 0);
        }
        regs.write(Ir::ERDP, Erdp(0).with(Erdp::EHB, 1));
        let size = regs.read(Ir::ERSTSZ) & Ir::ERSTSZ_MASK;
        let base = regs.read(Ir::ERSTBA) & Ir::ERSTBA_MASK;
        if self.iman()?.is_set(Iman::IE) || size != 0 || base != 0 {
            return Err(Fault::Protocol.into());
        }
        self.active = false;
        Ok(())
    }

    /// Recover event ring and ERST storage after stop, reset or removal.
    #[must_use]
    pub fn into_buffers(self) -> (D, D) {
        self.intr.into_buffers()
    }
}
