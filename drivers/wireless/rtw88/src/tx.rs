//! A TX queue's ring (Linux `pci.c`: `rtw_pci_init_tx_ring()`,
//! `rtw_pci_tx_write_data()`, `rtw_pci_tx_kick_off_queue()`,
//! `rtw_pci_tx_isr()`, `__pci_get_hw_tx_ring_rp()`).
//!
//! Each packet takes one descriptor slot: two 8-byte entries, the first
//! pointing at the TX packet descriptor, the second at the payload (see
//! [`wire::bd`](crate::wire::bd)). The packet descriptors live in the
//! ring's own memory, one per slot; a data frame's bytes stay the caller's
//! and are named by a [`Segment`]. An H2C packet is the transport's own
//! bytes, so [`TxRing::submit_inline`] copies it into the slot after its
//! descriptor (the slot must be large enough; see [`TxRing::new`]).
//!
//! Completion is the device's index moving past a slot
//! ([`TxRing::reclaim`]); the caller matches the reaped slots, oldest
//! first, to the frames it queued.

use hw::dma::Segment;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};
use realtek::ring::{BdIndex, hw_idx};

use crate::error::{Error, Fault, Invalid};
use crate::queue::TxQueue;
use crate::wire::bd::{TX_BD_SIZE, TxBd, psb_len};
use crate::wire::txdesc::TxDesc;

/// The alignment of a descriptor ring and of each packet-descriptor slot.
pub const BD_ALIGN: u64 = 8;

/// Which ring a [`RingPlan`] describes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RingId {
    /// A TX queue.
    Tx(TxQueue),
    /// The RX MPDU ring.
    Rx,
}

/// What a ring looks like to the registers
/// ([`Controller::setup`](crate::ctrl::Controller::setup)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingPlan {
    /// Which ring.
    pub ring: RingId,
    /// Descriptors.
    pub len: u16,
    /// Bus address of descriptor 0.
    pub addr: BusAddr,
}

/// The slots the device consumed since the last look, oldest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reclaimed {
    /// The oldest consumed slot.
    pub first: u16,
    /// How many.
    pub count: u16,
    /// The ring's length (for wrapping).
    pub len: u16,
}

impl Reclaimed {
    /// The consumed slots in order.
    pub fn slots(self) -> impl Iterator<Item = u16> {
        (0..self.count)
            .map(move |i| ((u32::from(self.first) + u32::from(i)) % u32::from(self.len)) as u16)
    }
}

/// A ring's index state, for moving it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxState {
    /// Descriptors.
    pub len: u16,
    /// Host index.
    pub wp: u16,
    /// Device index last seen.
    pub rp: u16,
    /// The host index last written to the device.
    pub rung: u16,
}

/// One TX queue: its descriptor ring, its packet-descriptor slots and a
/// register handle for the doorbell.
pub struct TxRing<D, M> {
    regs: M,
    queue: TxQueue,
    idx_reg: usize,
    bd: D,
    slots: D,
    slot_size: u16,
    desc_sz: u8,
    idx: BdIndex,
    rung: u16,
}

/// Is `[addr, addr + len)` reachable by a 32-bit descriptor?
#[inline]
pub(crate) fn below_4g(addr: BusAddr, len: usize) -> bool {
    addr.0.checked_add(len as u64).is_some_and(|e| e <= 1 << 32)
}

pub(crate) fn check<D: DmaBuffer>(buf: &D, need: usize, align: u64) -> Result<(), Invalid> {
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::BufferMisaligned { align });
    }
    if !below_4g(buf.bus_addr(), need) {
        return Err(Invalid::BufferAddress);
    }
    Ok(())
}

impl<D: DmaBuffer, M: Mmio> TxRing<D, M> {
    /// A ring for `queue` (any but [`TxQueue::Bcn`], which is a
    /// [`RsvdPage`](crate::rsvd::RsvdPage)) of `len` descriptors over `bd`,
    /// with `slots` split into `len` slots of `slot_size` bytes, each
    /// holding a `desc_sz`-byte packet descriptor (`chip->tx_pkt_desc_sz`)
    /// and, for [`submit_inline`](Self::submit_inline), the payload after
    /// it. Zeroes the descriptors; writes nothing to the device.
    pub fn new(
        regs: M,
        queue: TxQueue,
        desc_sz: u8,
        mut bd: D,
        mut slots: D,
        len: u16,
        slot_size: u16,
    ) -> Result<Self, Error> {
        let Some(idx_reg) = queue.idx() else {
            return Err(Invalid::Queue(queue as u8).into());
        };
        let idx = BdIndex::new(len).ok_or(Invalid::RingSize(u32::from(len)))?;
        if slot_size < u16::from(desc_sz) || u64::from(slot_size) % BD_ALIGN != 0 {
            return Err(Invalid::BufferTooSmall {
                need: usize::from(desc_sz),
                have: usize::from(slot_size),
            }
            .into());
        }
        let ring_bytes = usize::from(len) * TX_BD_SIZE;
        let slot_bytes = usize::from(len) * usize::from(slot_size);
        check(&bd, ring_bytes, BD_ALIGN)?;
        check(&slots, slot_bytes, BD_ALIGN)?;
        bd.zero(0, ring_bytes);
        bd.sync_for_device(0, ring_bytes);
        slots.zero(0, slot_bytes);
        slots.sync_for_device(0, slot_bytes);
        Ok(Self {
            regs,
            queue,
            idx_reg,
            bd,
            slots,
            slot_size,
            desc_sz,
            idx,
            rung: 0,
        })
    }

    /// The queue.
    #[inline]
    #[must_use]
    pub const fn queue(&self) -> TxQueue {
        self.queue
    }
    /// The ring indexes.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> &BdIndex {
        &self.idx
    }
    /// Packets that can be queued now (`avail_desc()`).
    #[inline]
    #[must_use]
    pub const fn avail(&self) -> u16 {
        self.idx.tx_avail()
    }
    /// Packets queued and not yet seen consumed.
    #[inline]
    #[must_use]
    pub const fn in_flight(&self) -> u16 {
        self.idx.tx_in_flight()
    }
    /// Packets queued since the last doorbell (`tx_queued` bit).
    #[inline]
    #[must_use]
    pub const fn needs_kick(&self) -> bool {
        self.idx.wp() != self.rung
    }
    /// `rtw_pci_tx_write()`'s stop condition: fewer than two descriptors free.
    #[inline]
    #[must_use]
    pub const fn should_stop(&self) -> bool {
        self.idx.tx_avail() < 2
    }
    /// `rtw_pci_tx_isr()`'s wake condition: more than four free.
    #[inline]
    #[must_use]
    pub const fn may_wake(&self) -> bool {
        self.idx.tx_avail() > 4
    }

    /// The ring for [`Controller::setup`](crate::ctrl::Controller::setup).
    #[must_use]
    pub fn plan(&self) -> RingPlan {
        RingPlan {
            ring: RingId::Tx(self.queue),
            len: self.idx.len(),
            addr: self.bd.bus_addr(),
        }
    }

    /// Queue one frame (`rtw_pci_tx_write_data()` without the kick):
    /// `desc` is the caller's packet descriptor (the queue's forced queue
    /// select replaces its `qsel`), `frame` the frame's bytes. Writes the
    /// packet descriptor and the descriptor slot and publishes both to the
    /// device's view of memory; the device sees nothing until
    /// [`kick`](Self::kick). Returns the slot.
    #[inline]
    pub fn transmit(&mut self, desc: &TxDesc, frame: Segment) -> Result<u16, Invalid> {
        if frame.len > u32::from(u16::MAX) {
            return Err(Invalid::FrameTooLong(frame.len));
        }
        if !below_4g(frame.addr, frame.len as usize) {
            return Err(Invalid::BufferAddress);
        }
        if self.idx.tx_avail() == 0 {
            return Err(Invalid::RingFull);
        }
        let slot = self.idx.wp();
        let at = usize::from(slot) * usize::from(self.slot_size);
        self.write_desc(at, desc);
        self.write_bd(slot, at, frame.addr.0 as u32, frame.len as u16);
        Ok(slot)
    }

    /// Queue one packet the transport owns (an H2C packet): its bytes are
    /// copied into the slot after the descriptor. Returns the slot.
    #[inline]
    pub fn submit_inline(&mut self, desc: &TxDesc, payload: &[u8]) -> Result<u16, Invalid> {
        let room = usize::from(self.slot_size) - usize::from(self.desc_sz);
        if payload.len() > room {
            return Err(Invalid::H2cTooLong(payload.len()));
        }
        if self.idx.tx_avail() == 0 {
            return Err(Invalid::RingFull);
        }
        let slot = self.idx.wp();
        let at = usize::from(slot) * usize::from(self.slot_size);
        let data = at + usize::from(self.desc_sz);
        self.slots.write_bytes(data, payload);
        self.slots.sync_for_device(data, payload.len());
        self.write_desc(at, desc);
        let addr = self.slots.bus_addr_at(data).0 as u32;
        self.write_bd(slot, at, addr, payload.len() as u16);
        Ok(slot)
    }

    fn write_desc(&mut self, at: usize, desc: &TxDesc) {
        let mut d = *desc;
        if let Some(q) = self.queue.qsel() {
            d.qsel = q;
        }
        let mut buf = [0u8; 48];
        let n = usize::from(self.desc_sz).min(buf.len());
        d.encode_into(&mut buf[..n]);
        self.slots.write_bytes(at, &buf[..n]);
        self.slots.sync_for_device(at, n);
    }

    fn write_bd(&mut self, slot: u16, at: usize, frame_addr: u32, frame_len: u16) {
        // linux: psb_len = (skb->len - 1) / 128 + 1, skb->len with the descriptor pushed
        let bd = TxBd {
            desc_len: u16::from(self.desc_sz),
            psb_len: psb_len(u32::from(self.desc_sz) + u32::from(frame_len)),
            desc_addr: self.slots.bus_addr_at(at).0 as u32,
            frame_len,
            frame_addr,
        };
        let off = usize::from(slot) * TX_BD_SIZE;
        self.bd.write_bytes(off, &bd.encode());
        self.bd.sync_for_device(off, TX_BD_SIZE);
        let _ = self.idx.tx_advance(1);
    }

    /// `rtw_pci_tx_kick_off_queue()`: [`Fence::DmaWrite`], then the host
    /// index into the queue's index register (one 16-bit store).
    #[inline]
    pub fn kick<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaWrite);
        self.regs.write16(self.idx_reg, self.idx.wp());
        self.rung = self.idx.wp();
    }

    /// `rtw_pci_tx_isr()`: read the device's index; every descriptor it
    /// passed is done. Returns the consumed slots, oldest first.
    pub fn reclaim(&mut self) -> Result<Reclaimed, Error> {
        let reg = self.regs.read32(self.idx_reg);
        if reg == u32::MAX {
            return Err(Error::Gone);
        }
        let first = self.idx.rp();
        let count = self.idx.tx_recalc(reg).ok_or(Fault::BadIndex {
            ring: self.queue as u8,
            idx: hw_idx(reg),
        })?;
        Ok(Reclaimed {
            first,
            count,
            len: self.idx.len(),
        })
    }

    /// `__pci_flush_queue()`'s test: has the device consumed everything
    /// published (`__pci_get_hw_tx_ring_rp() == ring->r.wp`)?
    pub fn drained(&self) -> Result<bool, Error> {
        let v = self.regs.read16(self.idx_reg + 2);
        if v == u16::MAX {
            return Err(Error::Gone);
        }
        Ok(v & 0xfff == self.idx.wp())
    }

    /// `rtw_pci_reset_buf_desc()` + `rtw_pci_free_tx_ring_skbs()`: indexes
    /// back to 0, every queued packet dropped. Returns how many were in
    /// flight. The device must be stopped (or its indexes cleared by
    /// `TXBD_RWPTR_CLR`, which [`Controller::setup`](crate::ctrl::Controller::setup) does).
    pub fn reset(&mut self) -> u16 {
        let n = self.idx.tx_in_flight();
        self.idx.reset();
        self.rung = 0;
        n
    }

    /// The index state.
    #[must_use]
    pub const fn state(&self) -> TxState {
        TxState {
            len: self.idx.len(),
            wp: self.idx.wp(),
            rp: self.idx.rp(),
            rung: self.rung,
        }
    }

    /// Rebuild a ring from its buffers and a reported state; `None` if the
    /// state does not fit the buffers. Writes nothing.
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        regs: M,
        queue: TxQueue,
        desc_sz: u8,
        bd: D,
        slots: D,
        slot_size: u16,
        s: TxState,
    ) -> Option<Self> {
        let idx_reg = queue.idx()?;
        let idx = BdIndex::restore(s.len, s.wp, s.rp)?;
        if s.rung >= s.len
            || slot_size < u16::from(desc_sz)
            || bd.len() < usize::from(s.len) * TX_BD_SIZE
            || slots.len() < usize::from(s.len) * usize::from(slot_size)
        {
            return None;
        }
        Some(Self {
            regs,
            queue,
            idx_reg,
            bd,
            slots,
            slot_size,
            desc_sz,
            idx,
            rung: s.rung,
        })
    }

    /// Give the buffers back: `(descriptors, packet-descriptor slots)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.bd, self.slots)
    }
}
