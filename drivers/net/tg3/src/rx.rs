//! The receive data path: the standard producer ring the host posts
//! buffers on and the receive return ring the chip writes completed
//! frames to (Linux `tg3_rx_prodring_alloc()`, `tg3_alloc_rx_data()`,
//! `tg3_rx()`, `tg3_recycle_rx()`).
//!
//! One [`RxQueue`] owns both rings, as one NAPI context owns them in
//! Linux without RSS. The chip takes standard BDs in order and returns
//! them in order on the one return ring, so the standard ring is a
//! [`hw::DescRing`] whose head the return BDs' cookies advance (a cookie
//! that does not name the head BD is a device fault, reported as
//! [`Rx::Foreign`]). The caller's buffer comes back in the [`Rx`] by bus
//! address (read from the standard BD the host wrote); the caller hands
//! a buffer back (the same, as `tg3_recycle_rx()` does, or a new one)
//! with [`RxQueue::post`].
//!
//! ## Memory ordering
//!
//! [`receive`](RxQueue::receive) takes the return ring's producer from the
//! status block snapshot (already fenced after its read), issues
//! [`Fence::DmaRead`] (Linux `rmb()`: "order the read of hw_idx and the
//! read of the opaque cookie") and syncs the BD for the CPU before reading
//! it. [`finish`](RxQueue::finish) issues [`Fence::DmaWrite`] ("Sync BD
//! data before updating mailbox") before the return-ring consumer and the
//! standard producer mailboxes.

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Ring, Slot};

use crate::error::{Error, Invalid};
use crate::regs::Mailboxes;
use crate::wire::rx::{
    self, EXT_RXD_SHIFT, EXT_RXD_SIZE, EXT_RXD_STD, RX_STD_DMA_SZ, RXD_SHIFT, RXD_SIZE, RetBd,
    Ring as Cookie, RxVerdict,
};

/// Alignment the queue asks of its ring memory.
pub const RING_ALIGN: u64 = 64;

/// Which producer ring a returned buffer was posted on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxRing {
    /// The standard ring.
    Std,
    /// The jumbo ring.
    Jumbo,
}

/// One return BD, as the data path hands it to the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A frame (or an errored frame) in the buffer at `addr`, which the
    /// chip has given back: deliver it (or drop it) and post a buffer on
    /// the same ring.
    Frame {
        /// The ring the buffer was posted on.
        ring: RxRing,
        /// The slot the buffer was posted at.
        slot: Slot,
        /// The buffer's bus address.
        addr: BusAddr,
        /// What `tg3_rx()` would do with it.
        verdict: RxVerdict,
    },
    /// A return BD whose cookie names no buffer this queue posted at the
    /// head of the ring it names (another ring, or out of order). Linux
    /// skips an unknown ring without reposting; an out-of-order cookie is
    /// a device fault. No buffer came back; reset if it repeats.
    Foreign {
        /// The cookie (`opaque`).
        opaque: u32,
    },
}

/// The standard producer ring, the jumbo producer ring when the MTU needs
/// it (`TG3_FLAG_JUMBO_RING_ENABLE`), and the receive return ring of one
/// queue.
pub struct RxQueue<D, M> {
    std: DescRing<D, ConstShift<RXD_SHIFT>>,
    jumbo: Option<DescRing<D, ConstShift<EXT_RXD_SHIFT>>>,
    ret_buf: D,
    ret: Ring,
    regs: M,
    mbox: Mailboxes,
    max_post: u32,
    std_dma_sz: u16,
    /// Return BDs consumed since the last consumer mailbox store.
    ret_dirty: bool,
}

impl<D: DmaBuffer, M: Mmio> RxQueue<D, M> {
    /// Bytes of standard ring memory a chip with `std` BDs needs.
    #[must_use]
    pub const fn std_bytes(std: u32) -> usize {
        std as usize * RXD_SIZE
    }
    /// Bytes of jumbo ring memory a chip with `jumbo` BDs needs
    /// (`TG3_RX_JMB_RING_BYTES`: extended BDs).
    #[must_use]
    pub const fn jumbo_bytes(jumbo: u32) -> usize {
        jumbo as usize * EXT_RXD_SIZE
    }
    /// Bytes of return ring memory a chip with `ret` BDs needs.
    #[must_use]
    pub const fn ret_bytes(ret: u32) -> usize {
        ret as usize * RXD_SIZE
    }

    /// A queue over `std_buf` (the chip's [`Rings::std`](crate::chip::Rings)
    /// BDs) and `ret_buf` ([`Rings::ret`](crate::chip::Rings) BDs), both
    /// 64-byte aligned, posting at most `max_post` buffers between
    /// mailbox writes ([`Chip::rx_std_max_post`](crate::chip::Chip::rx_std_max_post)).
    /// Zeroes both rings; nothing is posted until [`post`](Self::post) or
    /// [`fill`](Self::fill). The mailboxes are at their usual offsets and
    /// standard buffers are [`RX_STD_DMA_SZ`] bytes; see
    /// [`with_mailboxes`](Self::with_mailboxes),
    /// [`with_std_dma_size`](Self::with_std_dma_size) and
    /// [`with_jumbo`](Self::with_jumbo).
    pub fn new(
        std_buf: D,
        ret_buf: D,
        regs: M,
        rings: crate::chip::Rings,
        max_post: u32,
    ) -> Result<Self, Error> {
        let mut std = DescRing::new(std_buf, rings.std, ConstShift::<RXD_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        std.zero();
        let need = Self::ret_bytes(rings.ret);
        if ret_buf.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: ret_buf.len(),
            }
            .into());
        }
        if !ret_buf.bus_addr().is_aligned(RING_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: RING_ALIGN }.into());
        }
        let mut ret_buf = ret_buf;
        ret_buf.zero(0, need);
        ret_buf.sync_for_device(0, need);
        Ok(Self {
            std,
            jumbo: None,
            ret_buf,
            ret: Ring::new(rings.ret),
            regs,
            mbox: Mailboxes::DIRECT,
            max_post: max_post.max(1),
            std_dma_sz: RX_STD_DMA_SZ as u16,
            ret_dirty: false,
        })
    }

    /// Use `mbox` for the producer and consumer mailboxes (the 5906's sit
    /// behind `GRCMBOX_BASE`: [`Chip::mailboxes`](crate::chip::Chip::mailboxes)).
    #[must_use]
    pub fn with_mailboxes(mut self, mbox: Mailboxes) -> Self {
        self.mbox = mbox;
        self
    }

    /// Advertise `size` bytes per standard buffer (`tp->rx_pkt_map_sz`:
    /// the 5780 class at a jumbo MTU posts
    /// [`RX_JMB_DMA_SZ`](crate::wire::rx::RX_JMB_DMA_SZ) buffers on its
    /// standard ring, having no jumbo ring).
    #[must_use]
    pub fn with_std_dma_size(mut self, size: u16) -> Self {
        self.std_dma_sz = size;
        self
    }

    /// Add the jumbo producer ring over `buf` (`jumbo` extended BDs,
    /// [`jumbo_bytes`](Self::jumbo_bytes), 64-byte aligned), zeroed.
    pub fn with_jumbo(mut self, buf: D, jumbo: u32) -> Result<Self, Error> {
        let mut ring = DescRing::new(buf, jumbo, ConstShift::<EXT_RXD_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        self.jumbo = Some(ring);
        Ok(self)
    }

    /// Standard ring BDs.
    #[inline(always)]
    #[must_use]
    pub const fn std_size(&self) -> u32 {
        self.std.size()
    }
    /// Jumbo ring BDs (0 without one).
    #[inline]
    #[must_use]
    pub fn jumbo_size(&self) -> u32 {
        self.jumbo.as_ref().map_or(0, DescRing::size)
    }
    /// Return ring BDs.
    #[inline(always)]
    #[must_use]
    pub const fn ret_size(&self) -> u32 {
        self.ret.size()
    }
    /// The buffer size the standard BDs advertise.
    #[inline(always)]
    #[must_use]
    pub const fn std_dma_size(&self) -> u16 {
        self.std_dma_sz
    }
    /// Bus address of standard BD 0 (`RCVDBDI_STD_BD` host address).
    #[inline]
    #[must_use]
    pub fn std_bus_addr(&self) -> BusAddr {
        self.std.bus_addr()
    }
    /// Bus address of jumbo BD 0 (`RCVDBDI_JUMBO_BD` host address), when
    /// the queue has a jumbo ring.
    #[inline]
    #[must_use]
    pub fn jumbo_bus_addr(&self) -> Option<BusAddr> {
        self.jumbo.as_ref().map(DescRing::bus_addr)
    }
    /// Bus address of return BD 0 (the return ring control block).
    #[inline]
    #[must_use]
    pub fn ret_bus_addr(&self) -> BusAddr {
        self.ret_buf.bus_addr()
    }
    /// Standard buffers posted and not yet returned.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.std.len()
    }
    /// Jumbo buffers posted and not yet returned.
    #[inline]
    #[must_use]
    pub fn jumbo_posted(&self) -> u32 {
        self.jumbo.as_ref().map_or(0, DescRing::len)
    }
    /// Standard slots that can take a buffer.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.std.free()
    }
    /// The standard producer index (`tpr->rx_std_prod_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn std_producer(&self) -> Slot {
        self.std.tail()
    }
    /// The jumbo producer index (`tpr->rx_jmb_prod_idx`), 0 without a jumbo ring.
    #[inline]
    #[must_use]
    pub fn jumbo_producer(&self) -> Slot {
        self.jumbo.as_ref().map_or(Slot(0), DescRing::tail)
    }
    /// The return ring consumer (`tnapi->rx_rcb_ptr`).
    #[inline(always)]
    #[must_use]
    pub const fn ret_consumer(&self) -> Slot {
        self.ret.head()
    }

    /// Write a standard BD for the buffer at `addr` at the producer
    /// (`tg3_alloc_rx_data()`: `idx_len` the standard buffer size,
    /// `RXD_FLAG_END`, the cookie `RXD_OPAQUE_RING_STD | slot`). The chip
    /// may write [`std_dma_size`](Self::std_dma_size) bytes plus
    /// [`DMA_BYTE_ENAB`](crate::wire::rx::DMA_BYTE_ENAB) of slack.
    /// `None` when the ring is full. The mailbox store waits for
    /// [`finish`](Self::finish), except that after `max_post` unpublished
    /// buffers it is written at once (the 5750/5752/5755 erratum).
    #[inline]
    pub fn post<B: Barrier + ?Sized>(&mut self, hal: &B, addr: BusAddr) -> Option<Slot> {
        let slot = self.std.claim()?;
        self.std
            .write(slot, &rx::std_bd(addr.0, self.std_dma_sz, slot.0 as u16));
        let r = self.std.ring();
        if crate::ring::distance(r.size(), self.std.rung_tail().0, r.tail().0) >= self.max_post {
            self.std.ring_doorbell(hal, &self.regs, self.mbox.std_prod);
        }
        Some(slot)
    }

    /// Write an extended BD for the jumbo buffer at `addr` (at least
    /// [`RX_JMB_MAP_SZ`](crate::wire::rx::RX_JMB_MAP_SZ) bytes) at the
    /// jumbo producer. `None` when the ring is full or the queue has no
    /// jumbo ring. Published by [`finish`](Self::finish).
    #[inline]
    pub fn post_jumbo(&mut self, addr: BusAddr) -> Option<Slot> {
        let j = self.jumbo.as_mut()?;
        let slot = j.claim()?;
        j.write(slot, &rx::jumbo_bd(addr.0, slot.0 as u16));
        Some(slot)
    }

    /// Post a buffer per address in `addrs` until the ring is full, without
    /// any mailbox store (`tg3_rx_prodring_alloc()`: `up` publishes them).
    /// Returns how many were posted.
    pub fn fill(&mut self, addrs: impl IntoIterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for addr in addrs {
            let Some(slot) = self.std.claim() else { break };
            self.std
                .write(slot, &rx::std_bd(addr.0, self.std_dma_sz, slot.0 as u16));
            n += 1;
        }
        n
    }

    /// [`fill`](Self::fill) for the jumbo ring (`tp->rx_jumbo_pending`
    /// buffers). Returns how many were posted (0 without a jumbo ring).
    pub fn fill_jumbo(&mut self, addrs: impl IntoIterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for addr in addrs {
            if self.post_jumbo(addr).is_none() {
                break;
            }
            n += 1;
        }
        n
    }

    /// The next return BD at or before `producer` (the status block's
    /// `idx[0].rx_producer`), or `None` when the host has caught up.
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B, producer: u16) -> Option<Rx> {
        // Linux compares against the masked index (`sw_idx &= mask`).
        let _ = self
            .ret
            .set_tail(u32::from(producer) & (self.ret.size() - 1));
        let slot = self.ret.pop()?;
        self.ret_dirty = true;
        hal.fence(Fence::DmaRead);
        let off = slot.offset(RXD_SIZE);
        self.ret_buf.sync_for_cpu(off, RXD_SIZE);
        let mut b = [0u8; RXD_SIZE];
        self.ret_buf.read_bytes(off, &mut b);
        let bd = RetBd::decode(&b);
        let verdict = rx::verdict(&bd);
        match rx::ring_of(bd.opaque) {
            Cookie::Std(index) => {
                let head = self.std.head();
                if u32::from(index) != head.0 || self.std.is_empty() {
                    return Some(Rx::Foreign { opaque: bd.opaque });
                }
                let _ = self.std.pop();
                let at = head.offset(RXD_SIZE);
                Some(Rx::Frame {
                    ring: RxRing::Std,
                    slot: head,
                    addr: read_addr(self.std.buffer(), at),
                    verdict,
                })
            }
            Cookie::Jumbo(index) => {
                let Some(j) = self.jumbo.as_mut() else {
                    return Some(Rx::Foreign { opaque: bd.opaque });
                };
                let head = j.head();
                if u32::from(index) != head.0 || j.is_empty() {
                    return Some(Rx::Foreign { opaque: bd.opaque });
                }
                let _ = j.pop();
                let at = head.offset(EXT_RXD_SIZE) + EXT_RXD_STD;
                Some(Rx::Frame {
                    ring: RxRing::Jumbo,
                    slot: head,
                    addr: read_addr(j.buffer(), at),
                    verdict,
                })
            }
            Cookie::Unknown(_) => Some(Rx::Foreign { opaque: bd.opaque }),
        }
    }

    /// End of a receive pass (`tg3_rx()`'s tail): [`Fence::DmaWrite`], the
    /// return-ring consumer mailbox ("ACK the status ring") if BDs were
    /// consumed, then the standard and jumbo producer mailboxes if buffers
    /// were posted since they were last written.
    #[inline]
    pub fn finish<B: Barrier + ?Sized>(&mut self, hal: &B) {
        if self.ret_dirty {
            hal.fence(Fence::DmaWrite);
            self.regs.write(self.mbox.ret_con, self.ret.head().0);
            self.ret_dirty = false;
        }
        if self.std.needs_doorbell() {
            self.std.ring_doorbell(hal, &self.regs, self.mbox.std_prod);
        }
        if let Some(j) = self.jumbo.as_mut()
            && j.needs_doorbell()
        {
            j.ring_doorbell(hal, &self.regs, self.mbox.jmb_prod);
        }
    }

    /// Publish the posted buffers now (`up` does this through
    /// `tg3_reset_hw()`'s initial producer writes).
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.std.ring_doorbell(hal, &self.regs, self.mbox.std_prod);
        if let Some(j) = self.jumbo.as_mut() {
            j.ring_doorbell(hal, &self.regs, self.mbox.jmb_prod);
        }
    }

    /// The bus address posted at standard `slot` (for a caller that tracks
    /// buffers by slot rather than address).
    #[must_use]
    pub fn addr_at(&self, slot: Slot) -> BusAddr {
        read_addr(self.std.buffer(), slot.offset(RXD_SIZE))
    }

    /// Back to empty (`tg3_init_rings()` after `tg3_free_rings()`): zero
    /// every ring and clear every index. Every posted buffer is the
    /// caller's again; [`fill`](Self::fill) the rings before `up`.
    pub fn reset(&mut self) {
        self.std.reset();
        self.std.zero();
        if let Some(j) = self.jumbo.as_mut() {
            j.reset();
            j.zero();
        }
        let len = Self::ret_bytes(self.ret.size());
        self.ret_buf.zero(0, len);
        self.ret_buf.sync_for_device(0, len);
        self.ret.reset();
        self.ret_dirty = false;
    }

    /// The indices: `(std head, std rung producer, std producer, return consumer)`.
    #[must_use]
    pub const fn state(&self) -> (u32, u32, u32, u32) {
        (
            self.std.head().0,
            self.std.rung_tail().0,
            self.std.tail().0,
            self.ret.head().0,
        )
    }

    /// The return ring's memory, mutably (a device model or a benchmark
    /// writes return BDs through this).
    pub fn ret_buffer_mut(&mut self) -> &mut D {
        &mut self.ret_buf
    }

    /// Give both ring buffers back: `(standard, return)`; the jumbo ring's
    /// with [`into_all_buffers`](Self::into_all_buffers).
    pub fn into_buffers(self) -> (D, D) {
        (self.std.into_buffer(), self.ret_buf)
    }

    /// Give every ring buffer back: `(standard, jumbo, return)`.
    pub fn into_all_buffers(self) -> (D, Option<D>, D) {
        (
            self.std.into_buffer(),
            self.jumbo.map(DescRing::into_buffer),
            self.ret_buf,
        )
    }
}

/// The address a posted BD at `at` holds. The host wrote it; the chip only
/// read it, so a CPU sync of the address is all the read needs.
#[inline]
fn read_addr<D: DmaBuffer>(buf: &D, at: usize) -> BusAddr {
    buf.sync_for_cpu(at, 8);
    let hi = buf.read_u32_le(at + rx::off::ADDR_HI);
    let lo = buf.read_u32_le(at + rx::off::ADDR_LO);
    BusAddr((u64::from(hi) << 32) | u64::from(lo))
}
