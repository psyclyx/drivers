//! The receive data path: a descriptor ring over `DmaBuffer`, refilled
//! with caller-provided buffer addresses and drained on `DD` (Linux
//! `ixgbe_main.c`: `ixgbe_alloc_rx_buffers()`, `ixgbe_clean_rx_irq()`,
//! `ixgbe_is_non_eop()`, `ixgbe_cleanup_headers()`,
//! `ixgbe_process_skb_fields()`, `ixgbe_rx_checksum()`, `ixgbe_rx_hash()`;
//! 82599 datasheet §7.1).
//!
//! The caller owns the frame buffers: it posts their bus addresses with
//! [`RxQueue::refill`], and [`RxQueue::receive`] says which slot a frame
//! (or a piece of one) landed in and how long it is. Frames longer than a
//! buffer arrive as several descriptors, the last with `EOP`.
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `RDT` store (`wmb()` in `ixgbe_alloc_rx_buffers()`);
//! [`RxQueue::receive`] issues [`Fence::DmaRead`](hw::Fence) after seeing
//! `DD` and before reading the rest of the descriptor (`dma_rmb()` in
//! `ixgbe_clean_rx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::rdt;
use crate::tx::{QueueState, RING_ALIGN, check_geometry};
use crate::wire::rx::{
    RssType, RxChecksum, RxStatErr, RxWriteback, STATUS_OFFSET, rss_is_l4, rx_checksum_verdict,
    rx_read_desc,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IXGBE_RXBUFFER_2K`: Linux's buffer size.
pub const DEFAULT_BUFFER_LEN: u32 = 2048;
/// `IXGBE_RXBUFFER_3K`: the jumbo/large buffer.
pub const LARGE_BUFFER_LEN: u32 = 3072;
/// `IXGBE_RX_HDR_SIZE`: the header buffer `SRRCTL.BSIZEHDR` is given.
pub const HDR_SIZE: u32 = 256;

/// What the ring must know about how frames are delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Receive buffer size (`SRRCTL.BSIZEPKT`, 1 KiB granularity).
    pub buffer_len: u32,
    /// Deliver frames with frame errors (`NETIF_F_RXALL`).
    pub accept_errors: bool,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// The 82599 zero-UDP-checksum erratum (`__IXGBE_RX_CSUM_UDP_ZERO_ERR`).
    pub udp_zero_csum_err: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            buffer_len: DEFAULT_BUFFER_LEN,
            accept_errors: false,
            rx_csum: true,
            udp_zero_csum_err: false,
            rx_hash: true,
        }
    }
}

/// `SRRCTL.BSIZEPKT` for a buffer length: a multiple of 1 KiB, 1..=127 KiB.
#[inline]
#[must_use]
pub const fn bsizepkt(buffer_len: u32) -> Option<u32> {
    if buffer_len == 0 || !buffer_len.is_multiple_of(1024) || buffer_len > 127 * 1024 {
        return None;
    }
    Some(buffer_len >> 10)
}

/// A received frame, or a piece of one, in the caller's buffer at `slot`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrame {
    /// The descriptor (and so the buffer posted there).
    pub slot: Slot,
    /// Bytes written to the buffer.
    pub len: u16,
    /// This piece ends the frame (`EOP`).
    pub eop: bool,
    /// Status and error bits.
    pub status: RxStatErr,
    /// 802.1Q tag if `VP` (stripped by the hardware).
    pub vlan: Option<u16>,
    /// Hardware checksum verdict (`ixgbe_rx_checksum()`).
    pub checksum: RxChecksum,
    /// RSS hash (when `RXCSUM.PCSD` and the hash type is not `None`).
    pub rss: u32,
    /// RSS hash type.
    pub rss_type: RssType,
    /// An L4 hash (`ixgbe_rx_hash()`: `PKT_HASH_TYPE_L4`).
    pub rss_l4: bool,
    /// `pkt_info` (`wire::rx::pkt_type`).
    pub pkt_info: u16,
}

/// Why a descriptor was consumed without delivering a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// A frame error on the `EOP` descriptor
    /// (`IXGBE_RXDADV_ERR_FRAME_ERR_MASK`): discard any pieces collected.
    FrameError(RxStatErr),
}

/// One consumed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// A good frame or piece.
    Frame(RxFrame),
    /// The buffer at `slot` is free again but carried nothing usable.
    Dropped {
        /// The descriptor.
        slot: Slot,
        /// Why.
        reason: RxDrop,
    },
}

impl Rx {
    /// The slot either way (the caller re-posts its buffer).
    #[inline(always)]
    #[must_use]
    pub const fn slot(&self) -> Slot {
        match self {
            Rx::Frame(f) => f.slot,
            Rx::Dropped { slot, .. } => *slot,
        }
    }
}

/// A receive descriptor ring and its tail register: a [`DescRing`] of
/// 16-byte advanced descriptors whose doorbell is `RDT(index)`.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    rdt: Reg<u32>,
    index: u16,
    opts: RxOptions,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, multiple of 8)
    /// over `buf` for hardware queue `index`. Zeroes the descriptors.
    pub fn new(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        max_ring: u32,
        opts: RxOptions,
    ) -> Result<Self> {
        check_geometry(index, count, max_ring)?;
        bsizepkt(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            rdt: rdt(usize::from(index)),
            index,
            opts,
        })
    }

    /// Rebuild a queue from its buffer and reported [`state`](Self::state).
    pub fn from_parts(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        opts: RxOptions,
        state: QueueState,
    ) -> Option<Self> {
        check_geometry(index, count, u32::MAX).ok()?;
        bsizepkt(opts.buffer_len)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN).ok()?;
        ring.restore(state.head, state.rung, state.tail)
            .then_some(Self {
                ring,
                regs,
                rdt: rdt(usize::from(index)),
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

    /// Hardware queue index (`reg_idx`).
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
    /// Bytes of descriptor memory (`RDLEN`).
    #[inline(always)]
    #[must_use]
    pub fn len_bytes(&self) -> u32 {
        self.ring.len_bytes() as u32
    }
    /// Bus address of descriptor 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next descriptor to fill (`next_to_use`).
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Next descriptor the hardware completes (`next_to_clean`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// Buffers posted and not consumed.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.ring.len()
    }
    /// Descriptors the caller can still post (`ixgbe_desc_unused()`).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Options in effect.
    #[inline(always)]
    #[must_use]
    pub const fn options(&self) -> RxOptions {
        self.opts
    }
    /// Change the options (the controller does in `configure_rx_ring`).
    pub fn set_options(&mut self, opts: RxOptions) -> Result<()> {
        bsizepkt(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        self.opts = opts;
        Ok(())
    }
    /// Has the tail moved since the last `RDT` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Post buffers (`ixgbe_alloc_rx_buffers()` without the allocation):
    /// the read-format descriptor for each address at the tail until the
    /// ring is full. Returns how many. Does not ring `RDT`.
    #[inline]
    pub fn refill(&mut self, addrs: impl Iterator<Item = BusAddr>) -> u32 {
        let mut n = 0;
        for addr in addrs {
            if self.ring.push(&rx_read_desc(addr.0)).is_none() {
                break;
            }
            n += 1;
        }
        n
    }

    /// Post one buffer. `false` if the ring is full.
    #[inline]
    pub fn post(&mut self, addr: BusAddr) -> bool {
        self.refill(core::iter::once(addr)) == 1
    }

    /// Publish the tail: fence, one 32-bit store to `RDT`.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.ring.ring_doorbell(hal, &self.regs, self.rdt);
    }

    /// Is a completed descriptor at the head? One load and a compare.
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        if self.ring.is_empty() {
            return false;
        }
        let base = self.ring.offset(self.ring.head());
        let buf = self.ring.buffer();
        buf.sync_for_cpu(base + STATUS_OFFSET, 4);
        RxStatErr(buf.read_u32_le(base + STATUS_OFFSET)).is_set(RxStatErr::DD)
    }

    /// Consume the head descriptor if the hardware completed it
    /// (`ixgbe_clean_rx_irq()`'s loop body). The caller re-posts the
    /// slot's buffer (or a new one).
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Rx> {
        if !self.has_pending() {
            return None;
        }
        // "This memory barrier is needed to keep us from reading any other
        // fields out of the rx_desc until we know the descriptor has been
        // written back"
        hal.fence(Fence::DmaRead);
        let slot = self.ring.head();
        let base = self.ring.offset(slot);
        self.ring.buffer().sync_for_cpu(base, DESC_SIZE);
        let mut d = [0u8; DESC_SIZE];
        self.ring.buffer().read_bytes(base, &mut d);
        let wb = RxWriteback::decode(&d);
        let _ = self.ring.pop();
        let se = RxStatErr(wb.status_error.0);
        let eop = se.is_set(RxStatErr::EOP);
        // ixgbe_cleanup_headers(): "verify that packet does not have any
        // known errors" unless NETIF_F_RXALL.
        if eop && se.is_frame_error() && !self.opts.accept_errors {
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::FrameError(se),
            });
        }
        let rss_type = wb.rss_type();
        let checksum = if self.opts.rx_csum {
            rx_checksum_verdict(se, wb.pkt_info, self.opts.udp_zero_csum_err)
        } else {
            RxChecksum::None
        };
        Some(Rx::Frame(RxFrame {
            slot,
            len: wb.length,
            eop,
            status: se,
            vlan: se.is_set(RxStatErr::VP).then_some(wb.vlan),
            checksum,
            rss: if self.opts.rx_hash && rss_type != RssType::None {
                wb.rss
            } else {
                0
            },
            rss_type,
            rss_l4: rss_is_l4(rss_type),
            pkt_info: wb.pkt_info,
        }))
    }

    /// Back to empty after a reset (`ixgbe_clean_rx_ring()`); the caller
    /// re-posts its buffers.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory.
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Hand back the descriptor memory and the register handle.
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::rx::pkt_type;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = RxQueue<ArrayMmio<0x2000>, HostDma<Vec<u8>>>;

    fn queue(opts: RxOptions) -> Q {
        RxQueue::new(
            HostDma::new(vec![0xFFu8; 64 * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            64,
            8192,
            opts,
        )
        .unwrap()
    }

    fn complete(q: &mut Q, slot: u32, se: u32, len: u16, pkt_info: u16, rss: u32) {
        let wb = RxWriteback {
            pkt_info,
            hdr_info: 0,
            rss,
            status_error: intel_eth::desc::rx::RxStatErr(se),
            length: len,
            vlan: 0x0123,
        };
        q.buffer_mut().write_bytes(slot as usize * 16, &wb.encode());
    }

    #[test]
    fn receive_follows_ixgbe_clean_rx_irq() {
        let hal = NopHal::new();
        let mut q = queue(RxOptions {
            udp_zero_csum_err: true,
            ..RxOptions::default()
        });
        assert!(!q.has_pending(), "zeroed ring has no stale DD");
        assert_eq!(q.refill((0..10).map(|i| BusAddr(0x1000 * i))), 10);
        q.ring_doorbell(&hal);
        assert_eq!(q.mmio().word(rdt(0).offset), 10);
        assert!(q.receive(&hal).is_none());
        let ok = RxStatErr(0)
            .with(RxStatErr::DD, 1)
            .with(RxStatErr::EOP, 1)
            .with(RxStatErr::L4CS, 1)
            .with(RxStatErr::VP, 1)
            .0;
        complete(&mut q, 0, ok, 60, 0x0110 | 1, 0xABCD);
        let Some(Rx::Frame(f)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(
            (f.slot, f.len, f.eop, f.vlan, f.checksum),
            (Slot(0), 60, true, Some(0x123), RxChecksum::Good)
        );
        assert_eq!(
            (f.rss, f.rss_type, f.rss_l4),
            (0xABCD, RssType::TcpIpv4, true)
        );
        // A zero-checksum UDP frame on the 82599: no verdict.
        let udp = ok | RxStatErr(0).with(RxStatErr::TCPE, 1).0;
        complete(&mut q, 1, udp, 60, pkt_type::UDP, 0);
        let Some(Rx::Frame(f)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(f.checksum, RxChecksum::None);
        // A CRC error is dropped.
        complete(
            &mut q,
            2,
            ok | RxStatErr(0).with(RxStatErr::CE, 1).0,
            60,
            0,
            0,
        );
        assert!(matches!(
            q.receive(&hal),
            Some(Rx::Dropped { slot: Slot(2), .. })
        ));
        let s = q.state();
        let (buf, regs) = q.into_buffers();
        let q = Q::from_parts(buf, regs, 0, 64, RxOptions::default(), s).unwrap();
        assert_eq!(q.posted(), 7);
    }
}
