//! The receive data path: a ring of 16-byte LAN descriptors over
//! `DmaBuffer`, refilled with caller buffer addresses and drained on `DD`
//! (Linux `i40e_txrx.c`: `i40e_alloc_rx_buffers()`,
//! `i40e_release_rx_desc()`, `i40e_clean_rx_irq()`, `i40e_is_non_eop()`,
//! `i40e_cleanup_headers()`, `i40e_rx_checksum()`, `i40e_rx_hash()`).
//!
//! The caller owns the buffers: [`RxQueue::refill`] posts their bus
//! addresses, [`RxQueue::receive`] says which slot a frame (or a piece of
//! one) landed in. A frame longer than a buffer spans descriptors, the
//! last with `EOF`.
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] fences (`DmaWrite`) before the `QRX_TAIL`
//! store (`wmb()` in `i40e_release_rx_desc()`); [`RxQueue::receive`]
//! fences (`DmaRead`) after seeing `DD` and before reading the rest of
//! the descriptor (`dma_rmb()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::qrx_tail;
use crate::tx::{QueueState, RING_ALIGN, check_geometry};
use crate::wire::rx::{
    DESC_SHIFT, DESC_SIZE, QW1_OFFSET, RxChecksum, RxError, RxStatus, RxWriteback,
    checksum_verdict, read_desc,
};

/// `I40E_RXBUFFER_2048`.
pub const DEFAULT_BUFFER_LEN: u32 = 2048;
/// `I40E_RXBUFFER_3072`.
pub const LARGE_BUFFER_LEN: u32 = 3072;
/// `dbuff`'s granularity (`BIT(I40E_RXQ_CTX_DBUFF_SHIFT)`).
pub const BUFFER_GRANULE: u32 = 128;
/// The largest buffer the 7-bit `dbuff` holds.
pub const MAX_BUFFER_LEN: u32 = 127 * BUFFER_GRANULE;

/// How frames are delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Buffer size (`rx_buf_len`; the context's `dbuff`, 128-byte units).
    pub buffer_len: u32,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            buffer_len: DEFAULT_BUFFER_LEN,
            rx_csum: true,
            rx_hash: true,
        }
    }
}

/// The context's `dbuff` for a buffer length (`DIV_ROUND_UP(rx_buf_len,
/// 128)`), if it fits.
#[inline]
#[must_use]
pub const fn dbuff(buffer_len: u32) -> Option<u8> {
    if buffer_len == 0 || buffer_len > MAX_BUFFER_LEN {
        return None;
    }
    Some(buffer_len.div_ceil(BUFFER_GRANULE) as u8)
}

/// A received frame or piece, in the caller's buffer at `slot`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrame {
    /// The descriptor (and the buffer posted there).
    pub slot: Slot,
    /// Bytes written to the buffer (`LENGTH_PBUF`).
    pub len: u16,
    /// This piece ends the frame (`EOF`).
    pub eop: bool,
    /// The stripped 802.1Q tag (`L2TAG1P`).
    pub vlan: Option<u16>,
    /// Checksum verdict.
    pub checksum: RxChecksum,
    /// RSS hash (`FLTSTAT` = RSS).
    pub rss: Option<u32>,
    /// `PTYPE`.
    pub ptype: u8,
    /// Status bits.
    pub status: RxStatus,
}

/// Why a descriptor was consumed without a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// `RXE` on the `EOF` descriptor (`i40e_cleanup_headers()`): discard
    /// any pieces collected.
    FrameError(RxError),
}

/// One consumed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A good frame or piece.
    Frame(RxFrame),
    /// The buffer at `slot` is free again and carried nothing usable.
    Dropped {
        /// The descriptor.
        slot: Slot,
        /// Why.
        reason: RxDrop,
    },
}

impl Rx {
    /// The slot either way.
    #[inline(always)]
    #[must_use]
    pub const fn slot(&self) -> Slot {
        match self {
            Rx::Frame(f) => f.slot,
            Rx::Dropped { slot, .. } => *slot,
        }
    }
}

/// A receive queue: a [`DescRing`] of 16-byte descriptors and
/// `QRX_TAIL(index)`.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    tail: Reg<u32>,
    index: u16,
    opts: RxOptions,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, multiple of 32)
    /// over `buf` (128-byte aligned) for PF queue `index`. Zeroes it.
    pub fn new(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        max_ring: u32,
        opts: RxOptions,
    ) -> Result<Self> {
        check_geometry(index, count, max_ring)?;
        dbuff(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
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

    /// Rebuild from a buffer and a reported [`state`](Self::state).
    pub fn from_parts(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        opts: RxOptions,
        state: QueueState,
    ) -> Option<Self> {
        check_geometry(index, count, u32::MAX).ok()?;
        dbuff(opts.buffer_len)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN).ok()?;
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
    /// PF queue index.
    #[inline(always)]
    #[must_use]
    pub const fn index(&self) -> u16 {
        self.index
    }
    /// Descriptors.
    #[inline(always)]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.ring.size()
    }
    /// The options.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> RxOptions {
        self.opts
    }
    /// Bus address of descriptor 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Descriptors that can take a buffer (`I40E_DESC_UNUSED`).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Buffers posted and not yet returned.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.ring.len()
    }

    /// Post one buffer (`i40e_alloc_rx_buffers()`'s write of `pkt_addr`
    /// with `hdr_addr` zero); `false` if the ring is full.
    #[inline]
    pub fn post(&mut self, addr: BusAddr) -> bool {
        self.ring.push(&read_desc(addr.0)).is_some()
    }

    /// Post buffers until the ring is full or `addrs` runs out; returns
    /// how many.
    #[inline]
    pub fn refill(&mut self, addrs: impl Iterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for a in addrs {
            if !self.post(a) {
                break;
            }
            n += 1;
        }
        n
    }

    /// Publish the tail (`i40e_release_rx_desc()`): fence, one store.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.ring.ring_doorbell(hal, &self.regs, self.tail);
    }

    /// Take the next written-back descriptor, if any: one load of
    /// `status_error_len`, then (on `DD`) a `DmaRead` fence, the rest of
    /// the descriptor, and the head advanced.
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Rx> {
        if self.ring.is_empty() {
            return None;
        }
        let slot = self.ring.head();
        let off = self.ring.offset(slot);
        let buf = self.ring.buffer();
        buf.sync_for_cpu(off + QW1_OFFSET, 8);
        let qw1 = buf.read_u64_le(off + QW1_OFFSET);
        if qw1 & 1 == 0 {
            return None;
        }
        hal.fence(Fence::DmaRead);
        buf.sync_for_cpu(off, DESC_SIZE);
        let mut raw = [0u8; DESC_SIZE];
        buf.read_bytes(off, &mut raw);
        let w = RxWriteback::decode(&raw);
        let _ = self.ring.pop();
        let eop = w.status.is_set(RxStatus::EOF);
        if eop && w.error.is_set(RxError::RXE) {
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::FrameError(w.error),
            });
        }
        Some(Rx::Frame(RxFrame {
            slot,
            len: w.length,
            eop,
            vlan: w.vlan(),
            checksum: if self.opts.rx_csum && eop {
                checksum_verdict(w.status, w.error)
            } else {
                RxChecksum::None
            },
            rss: if self.opts.rx_hash {
                w.rss_hash()
            } else {
                None
            },
            ptype: w.ptype,
            status: w.status,
        }))
    }

    /// Back to empty after the queue is disabled (`i40e_clean_rx_ring()`).
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory (tests).
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Hand back the memory and the register handle.
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::{Bar, big};
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::boxed::Box;
    use std::vec;

    #[test]
    fn dbuff_follows_div_round_up() {
        assert_eq!(dbuff(2048), Some(16));
        assert_eq!(dbuff(1536 - 2), Some(12));
        assert_eq!(dbuff(0), None);
        assert_eq!(dbuff(16 * 1024), None);
    }

    #[test]
    fn frames_are_taken_on_dd() {
        big(|| {
            let hal = NopHal::new();
            let regs = Box::new(Bar::new());
            let mut q = RxQueue::new(
                HostDma::new(vec![0u8; 64 * 16], BusAddr(0x10_0000)),
                &*regs,
                3,
                64,
                4096,
                RxOptions::default(),
            )
            .unwrap();
            assert_eq!(
                q.refill((0..100).map(|i| BusAddr(0x20_0000 + i * 2048))),
                63
            );
            q.ring_doorbell(&hal);
            assert_eq!(regs.word(qrx_tail(3).offset), 63);
            assert_eq!(q.receive(&hal), None);
            let w = RxWriteback {
                status: RxStatus(0)
                    .with(RxStatus::DD, 1)
                    .with(RxStatus::EOF, 1)
                    .with(RxStatus::L3L4P, 1)
                    .with(RxStatus::L2TAG1P, 1),
                l2tag1: 42,
                length: 60,
                ..RxWriteback::default()
            };
            q.buffer_mut().write_bytes(0, &w.encode());
            let Some(Rx::Frame(f)) = q.receive(&hal) else {
                panic!("no frame")
            };
            assert_eq!(
                (f.slot, f.len, f.eop, f.vlan),
                (Slot(0), 60, true, Some(42))
            );
            assert_eq!(f.checksum, RxChecksum::Good);
            let bad = RxWriteback {
                error: RxError(0).with(RxError::RXE, 1),
                ..w
            };
            q.buffer_mut().write_bytes(16, &bad.encode());
            assert!(matches!(
                q.receive(&hal),
                Some(Rx::Dropped { slot: Slot(1), .. })
            ));
        });
    }
}
