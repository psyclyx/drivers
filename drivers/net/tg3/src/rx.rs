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
use crate::regs::{MAILBOX_RCVRET_CON_IDX_0, TG3_RX_STD_PROD_IDX_REG};
use crate::wire::rx::{self, RX_STD_DMA_SZ, RXD_SHIFT, RXD_SIZE, RetBd, Ring as Cookie, RxVerdict};

/// Alignment the queue asks of its ring memory.
pub const RING_ALIGN: u64 = 64;

/// One return BD, as the data path hands it to the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A frame (or an errored frame) in the buffer at `addr`, which the
    /// chip has given back: deliver it (or drop it) and post a buffer.
    Frame {
        /// The standard ring slot the buffer was posted at.
        slot: Slot,
        /// The buffer's bus address.
        addr: BusAddr,
        /// What `tg3_rx()` would do with it.
        verdict: RxVerdict,
    },
    /// A return BD whose cookie names no buffer this queue posted at the
    /// head of its standard ring (another ring, or out of order). Linux
    /// skips an unknown ring without reposting; an out-of-order cookie is
    /// a device fault. No buffer came back; reset if it repeats.
    Foreign {
        /// The cookie (`opaque`).
        opaque: u32,
    },
}

/// The standard producer ring and the receive return ring of one queue.
pub struct RxQueue<D, M> {
    std: DescRing<D, ConstShift<RXD_SHIFT>>,
    ret_buf: D,
    ret: Ring,
    regs: M,
    max_post: u32,
    /// Return BDs consumed since the last consumer mailbox store.
    ret_dirty: bool,
}

impl<D: DmaBuffer, M: Mmio> RxQueue<D, M> {
    /// Bytes of standard ring memory a chip with `std` BDs needs.
    #[must_use]
    pub const fn std_bytes(std: u32) -> usize {
        std as usize * RXD_SIZE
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
    /// [`fill`](Self::fill).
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
            ret_buf,
            ret: Ring::new(rings.ret),
            regs,
            max_post: max_post.max(1),
            ret_dirty: false,
        })
    }

    /// Standard ring BDs.
    #[inline(always)]
    #[must_use]
    pub const fn std_size(&self) -> u32 {
        self.std.size()
    }
    /// Return ring BDs.
    #[inline(always)]
    #[must_use]
    pub const fn ret_size(&self) -> u32 {
        self.ret.size()
    }
    /// Bus address of standard BD 0 (`RCVDBDI_STD_BD` host address).
    #[inline]
    #[must_use]
    pub fn std_bus_addr(&self) -> BusAddr {
        self.std.bus_addr()
    }
    /// Bus address of return BD 0 (the return ring control block).
    #[inline]
    #[must_use]
    pub fn ret_bus_addr(&self) -> BusAddr {
        self.ret_buf.bus_addr()
    }
    /// Buffers posted and not yet returned.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.std.len()
    }
    /// Slots that can take a buffer.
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
    /// The return ring consumer (`tnapi->rx_rcb_ptr`).
    #[inline(always)]
    #[must_use]
    pub const fn ret_consumer(&self) -> Slot {
        self.ret.head()
    }

    /// Write a standard BD for the buffer at `addr` at the producer
    /// (`tg3_alloc_rx_data()`: `idx_len = TG3_RX_STD_DMA_SZ`,
    /// `RXD_FLAG_END`, the cookie `RXD_OPAQUE_RING_STD | slot`). The chip
    /// may write [`RX_STD_MAP_SZ`](crate::wire::rx::RX_STD_MAP_SZ) bytes.
    /// `None` when the ring is full. The mailbox store waits for
    /// [`finish`](Self::finish), except that after `max_post` unpublished
    /// buffers it is written at once (the 5750/5752/5755 erratum).
    #[inline]
    pub fn post<B: Barrier + ?Sized>(&mut self, hal: &B, addr: BusAddr) -> Option<Slot> {
        let slot = self.std.claim()?;
        self.std.write(
            slot,
            &rx::std_bd(addr.0, RX_STD_DMA_SZ as u16, slot.0 as u16),
        );
        let r = self.std.ring();
        if crate::ring::distance(r.size(), self.std.rung_tail().0, r.tail().0) >= self.max_post {
            self.std
                .ring_doorbell(hal, &self.regs, TG3_RX_STD_PROD_IDX_REG);
        }
        Some(slot)
    }

    /// Post a buffer per address in `addrs` until the ring is full, without
    /// any mailbox store (`tg3_rx_prodring_alloc()`: `up` publishes them).
    /// Returns how many were posted.
    pub fn fill(&mut self, addrs: impl IntoIterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for addr in addrs {
            let Some(slot) = self.std.claim() else { break };
            self.std.write(
                slot,
                &rx::std_bd(addr.0, RX_STD_DMA_SZ as u16, slot.0 as u16),
            );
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
        let head = self.std.head();
        match rx::ring_of(bd.opaque) {
            Cookie::Std(index) if u32::from(index) == head.0 && !self.std.is_empty() => {
                let _ = self.std.pop();
                let at = head.offset(RXD_SIZE);
                // The host wrote this BD; the chip only read it.
                self.std.buffer().sync_for_cpu(at, 8);
                let hi = self.std.buffer().read_u32_le(at + rx::off::ADDR_HI);
                let lo = self.std.buffer().read_u32_le(at + rx::off::ADDR_LO);
                Some(Rx::Frame {
                    slot: head,
                    addr: BusAddr((u64::from(hi) << 32) | u64::from(lo)),
                    verdict: rx::verdict(&bd),
                })
            }
            _ => Some(Rx::Foreign { opaque: bd.opaque }),
        }
    }

    /// End of a receive pass (`tg3_rx()`'s tail): [`Fence::DmaWrite`], the
    /// return-ring consumer mailbox ("ACK the status ring") if BDs were
    /// consumed, then the standard producer mailbox if buffers were
    /// posted since it was last written.
    #[inline]
    pub fn finish<B: Barrier + ?Sized>(&mut self, hal: &B) {
        if self.ret_dirty {
            hal.fence(Fence::DmaWrite);
            self.regs.write(MAILBOX_RCVRET_CON_IDX_0, self.ret.head().0);
            self.ret_dirty = false;
        }
        if self.std.needs_doorbell() {
            self.std
                .ring_doorbell(hal, &self.regs, TG3_RX_STD_PROD_IDX_REG);
        }
    }

    /// Publish the posted buffers now (`up` does this through
    /// `tg3_reset_hw()`'s initial producer write).
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.std
            .ring_doorbell(hal, &self.regs, TG3_RX_STD_PROD_IDX_REG);
    }

    /// The bus address posted at `slot` (for a caller that tracks buffers
    /// by slot rather than address).
    #[must_use]
    pub fn addr_at(&self, slot: Slot) -> BusAddr {
        let at = slot.offset(RXD_SIZE);
        self.std.buffer().sync_for_cpu(at, 8);
        let hi = self.std.buffer().read_u32_le(at + rx::off::ADDR_HI);
        let lo = self.std.buffer().read_u32_le(at + rx::off::ADDR_LO);
        BusAddr((u64::from(hi) << 32) | u64::from(lo))
    }

    /// Back to empty (`tg3_init_rings()` after `tg3_free_rings()`): zero
    /// both rings and clear every index. Every posted buffer is the
    /// caller's again; [`fill`](Self::fill) the ring before `up`.
    pub fn reset(&mut self) {
        self.std.reset();
        self.std.zero();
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

    /// Give both ring buffers back: `(standard, return)`.
    pub fn into_buffers(self) -> (D, D) {
        (self.std.into_buffer(), self.ret_buf)
    }
}
