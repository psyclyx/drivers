//! The receive data path: 32-byte flexible descriptors over `DmaBuffer`,
//! refilled with caller buffer addresses, drained on `DD`; the doorbell is
//! `QRX_TAIL(q)` (Linux `ice_txrx.c` `ice_clean_rx_irq()`,
//! `ice_is_non_eop()`; `ice_txrx_lib.c` `ice_release_rx_desc()`,
//! `ice_rx_csum()`, `ice_rx_hash()`, `ice_process_skb_fields()`;
//! `libeth_rx_alloc()` for the refill).
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] fences `DmaWrite` before the `QRX_TAIL`
//! store (`wmb()` in `ice_release_rx_desc()`), and like Linux stores the
//! tail rounded down to a multiple of 8 ("hardware ignores the lower 3
//! bits"); [`RxQueue::receive`] fences `DmaRead` after seeing `DD`
//! (`dma_rmb()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::{MAX_RX_QUEUES, qrx_tail};
use crate::tx::{QueueState, RING_ALIGN, check_geometry};
use crate::wire::ctx::DBUF_SHIFT;
use crate::wire::desc::{
    RX_DESC_SHIFT, RX_DESC_SIZE, RX_STATUS0_OFFSET, RxChecksum, RxStatus0, RxWriteback,
    rx_checksum, rx_read_desc,
};

/// `ICE_RXBUF_2048`: the buffer size Linux uses at the standard MTU.
pub const DEFAULT_BUFFER_LEN: u32 = 2048;
/// `ICE_DFLT_NUM_RX_DESC`.
pub const DEFAULT_RX_RING: u32 = 2048;
/// The largest data buffer the context's 7-bit `dbuf` expresses.
pub const MAX_BUFFER_LEN: u32 = 127 << DBUF_SHIFT;

/// Options of a receive ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Data buffer bytes (a multiple of 128, at most 16256).
    pub buffer_len: u32,
    /// Deliver frames with MAC errors (`NETIF_F_RXALL`).
    pub accept_errors: bool,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            buffer_len: DEFAULT_BUFFER_LEN,
            accept_errors: false,
            rx_csum: true,
            rx_hash: true,
        }
    }
}

/// `dbuf` for a buffer length: 128-byte units, 1..=127.
#[must_use]
pub const fn dbuf(buffer_len: u32) -> Option<u8> {
    if buffer_len == 0 || !buffer_len.is_multiple_of(1 << DBUF_SHIFT) || buffer_len > MAX_BUFFER_LEN
    {
        return None;
    }
    Some((buffer_len >> DBUF_SHIFT) as u8)
}

/// A received frame, or a piece of one, in the caller's buffer at `slot`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrame {
    /// The descriptor (and so the buffer posted there).
    pub slot: Slot,
    /// Bytes written to the buffer.
    pub len: u16,
    /// This piece ends the frame (`EOF`).
    pub eop: bool,
    /// Status and error bits.
    pub status: RxStatus0,
    /// The stripped 802.1Q tag (`L2TAG1P`).
    pub vlan: Option<u16>,
    /// Checksum verdict.
    pub checksum: RxChecksum,
    /// RSS hash (`RSS_VALID`).
    pub rss: Option<u32>,
    /// Packet type.
    pub ptype: u16,
}

/// One consumed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A good frame or piece.
    Frame(RxFrame),
    /// The buffer at `slot` is free again but carried a MAC error
    /// (`RXE` on the last piece; `ice_cleanup_headers()` drops it).
    Dropped {
        /// The descriptor.
        slot: Slot,
        /// The status.
        status: RxStatus0,
    },
}

/// A receive ring and its tail register.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<RX_DESC_SHIFT>>,
    regs: M,
    tail: Reg<u32>,
    index: u16,
    opts: RxOptions,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, a multiple of 32)
    /// over `buf` for absolute Rx queue `index`. Zeroes the descriptors.
    pub fn new(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        max_ring: u32,
        opts: RxOptions,
    ) -> Result<Self> {
        check_geometry(index, MAX_RX_QUEUES, count, max_ring)?;
        dbuf(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        let mut ring = DescRing::new(buf, count, ConstShift::<RX_DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            tail: qrx_tail(usize::from(index)),
            index,
            opts,
        })
    }

    /// Rebuild from a buffer and the reported [`state`](Self::state).
    pub fn from_parts(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        opts: RxOptions,
        state: QueueState,
    ) -> Option<Self> {
        check_geometry(index, MAX_RX_QUEUES, count, u32::MAX).ok()?;
        dbuf(opts.buffer_len)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<RX_DESC_SHIFT>, RING_ALIGN).ok()?;
        ring.restore(state.head, state.rung, state.tail)
            .then_some(Self {
                ring,
                regs,
                tail: qrx_tail(usize::from(index)),
                index,
                opts,
            })
    }

    /// The indices.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> QueueState {
        QueueState {
            head: self.ring.head().0,
            rung: self.ring.rung_tail().0,
            tail: self.ring.tail().0,
        }
    }
    /// Absolute queue index.
    #[inline(always)]
    #[must_use]
    pub const fn index(&self) -> u16 {
        self.index
    }
    /// Descriptors in the ring.
    #[inline(always)]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.ring.size()
    }
    /// Bus address of descriptor 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// The options.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> RxOptions {
        self.opts
    }
    /// Buffers posted and not consumed.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.ring.len()
    }
    /// Slots the caller can still post.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Next slot hardware completes.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// Has the tail moved since the last doorbell?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Post buffers at the tail until the ring is full; returns how many.
    /// Does not ring the doorbell.
    #[inline]
    pub fn refill(&mut self, addrs: impl Iterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for a in addrs {
            if self.ring.push(&rx_read_desc(a.0)).is_none() {
                break;
            }
            n += 1;
        }
        n
    }

    /// Post one buffer; `false` if the ring is full.
    #[inline]
    pub fn post(&mut self, addr: BusAddr) -> bool {
        self.refill(core::iter::once(addr)) == 1
    }

    /// Publish the tail: fence, one store of the tail rounded down to 8
    /// (`ice_release_rx_desc()`).
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        let (regs, tail) = (&self.regs, self.tail);
        let val = self.ring.tail().0 & !7;
        self.ring.ring_doorbell_with(hal, || regs.write(tail, val));
    }

    /// Is a completed descriptor at the head? One load and a compare.
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        if self.ring.is_empty() {
            return false;
        }
        let off = self.ring.offset(self.ring.head()) + RX_STATUS0_OFFSET;
        let buf = self.ring.buffer();
        buf.sync_for_cpu(off, 2);
        RxStatus0(buf.read_u16_le(off)).is_set(RxStatus0::DD)
    }

    /// Consume the head descriptor if done (`ice_clean_rx_irq()`'s loop
    /// body). The caller re-posts the slot's buffer.
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Rx> {
        if !self.has_pending() {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let slot = self.ring.head();
        let off = self.ring.offset(slot);
        self.ring.buffer().sync_for_cpu(off, RX_DESC_SIZE);
        let mut d = [0u8; RX_DESC_SIZE];
        self.ring.buffer().read_bytes(off, &mut d);
        let wb = RxWriteback::decode(&d);
        let _ = self.ring.pop();
        let s = wb.status0;
        let eop = s.is_set(RxStatus0::EOF);
        if eop && s.is_set(RxStatus0::RXE) && !self.opts.accept_errors {
            return Some(Rx::Dropped { slot, status: s });
        }
        Some(Rx::Frame(RxFrame {
            slot,
            len: wb.pkt_len,
            eop,
            status: s,
            vlan: s.is_set(RxStatus0::L2TAG1P).then_some(wb.l2tag1),
            checksum: if self.opts.rx_csum {
                rx_checksum(s)
            } else {
                RxChecksum::None
            },
            rss: (self.opts.rx_hash && s.is_set(RxStatus0::RSS_VALID)).then_some(wb.rss_hash),
            ptype: wb.ptype,
        }))
    }

    /// Back to empty (`ice_clean_rx_ring()`); the caller re-posts.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }
    /// The descriptor memory.
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// The descriptor memory, mutably (a test device writes completions through it).
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Hand back the descriptor memory and register handle.
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testbar::{Bar, with_bar};
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    type Q<'a> = RxQueue<&'a Bar, HostDma<Vec<u8>>>;

    fn queue(r: &Bar) -> Q<'_> {
        RxQueue::new(
            HostDma::new(vec![0u8; 64 * 32], BusAddr(0x20_0000)),
            r,
            3,
            64,
            8160,
            RxOptions::default(),
        )
        .unwrap()
    }

    fn complete(q: &mut Q<'_>, slot: u32, wb: RxWriteback) {
        q.ring
            .buffer_mut()
            .write_bytes(slot as usize * 32, &wb.encode());
    }

    #[test]
    fn refill_rounds_the_tail_and_receive_decodes() {
        with_bar(|r| {
            let hal = NopHal::new();
            let mut q = queue(r);
            assert_eq!(q.refill((0..13).map(|i| BusAddr(0x1000 * (i + 1)))), 13);
            q.ring_doorbell(&hal);
            assert_eq!(r.word(qrx_tail(3).offset), 8);
            assert!(q.receive(&hal).is_none());
            let s = RxStatus0(0)
                .with(RxStatus0::DD, 1)
                .with(RxStatus0::EOF, 1)
                .with(RxStatus0::L3L4P, 1)
                .with(RxStatus0::RSS_VALID, 1)
                .with(RxStatus0::L2TAG1P, 1);
            complete(
                &mut q,
                0,
                RxWriteback {
                    rxdid: 2,
                    ptype: 24,
                    pkt_len: 60,
                    status0: s,
                    l2tag1: 7,
                    rss_hash: 99,
                },
            );
            let Some(Rx::Frame(f)) = q.receive(&hal) else {
                panic!()
            };
            assert_eq!(
                (f.slot, f.len, f.eop, f.vlan, f.rss),
                (Slot(0), 60, true, Some(7), Some(99))
            );
            assert_eq!(f.checksum, RxChecksum::Good);
            complete(
                &mut q,
                1,
                RxWriteback {
                    status0: s.with(RxStatus0::RXE, 1),
                    ..RxWriteback::default()
                },
            );
            assert!(matches!(
                q.receive(&hal),
                Some(Rx::Dropped { slot: Slot(1), .. })
            ));
            assert_eq!(q.posted(), 11);
        });
    }

    #[test]
    fn options_are_checked() {
        assert_eq!(dbuf(2048), Some(16));
        assert_eq!(dbuf(100), None);
        assert_eq!(dbuf(16384), None);
        with_bar(|r| {
            let bad = RxOptions {
                buffer_len: 1000,
                ..RxOptions::default()
            };
            assert!(
                RxQueue::new(
                    HostDma::new(vec![0u8; 64 * 32], BusAddr(0)),
                    r,
                    0,
                    64,
                    8160,
                    bad
                )
                .is_err()
            );
            assert!(
                RxQueue::new(
                    HostDma::new(vec![0u8; 64 * 32], BusAddr(0)),
                    r,
                    2048,
                    64,
                    8160,
                    RxOptions::default()
                )
                .is_err()
            );
        });
    }
}
