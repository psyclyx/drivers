//! The receive data path: a descriptor ring over `DmaBuffer`, refilled
//! with caller-provided buffer addresses and drained on `DD` (Linux
//! `igb_main.c`: `igb_alloc_rx_buffers()`, `igb_clean_rx_irq()`,
//! `igb_is_non_eop()`, `igb_cleanup_headers()`, `igb_process_skb_fields()`;
//! 82576EB datasheet §7.1).
//!
//! The caller owns the frame buffers: it posts their bus addresses with
//! [`RxQueue::refill`], and [`RxQueue::receive`] tells it which slot a
//! frame (or a piece of one) landed in and how long it is. Frames longer
//! than a buffer arrive as several descriptors, the last with `EOP`
//! (`igb_is_non_eop()`); the caller concatenates. The driver never
//! touches payload.
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `RDT` store (Linux `dma_wmb()` in `igb_alloc_rx_buffers()`);
//! [`RxQueue::receive`] issues [`Fence::DmaRead`](hw::Fence) after
//! seeing `DD` and before reading the rest of the descriptor (`dma_rmb()`
//! in `igb_clean_rx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::rdt;
use crate::tx::{RING_ALIGN, check_geometry};
use crate::wire::rx::{
    RssType, RxChecksum, RxStatErr, RxWriteback, STATUS_OFFSET, rx_checksum_verdict, rx_read_desc,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IGB_RXBUFFER_2048`: Linux's buffer size.
pub const DEFAULT_BUFFER_LEN: u32 = 2048;
/// `IGB_RXBUFFER_3072`: the jumbo/large buffer.
pub const LARGE_BUFFER_LEN: u32 = 3072;
/// `IGB_RX_HDR_LEN`: the header buffer size `SRRCTL.BSIZEHDR` is given
/// (unused without header split, but programmed).
pub const HDR_LEN: u32 = 256;

/// What the ring must know about how frames are delivered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Receive buffer size (`SRRCTL.BSIZEPKT`, 1 KiB granularity).
    pub buffer_len: u32,
    /// The MAC strips the FCS (`RCTL.SECRC`, always set by igb); when
    /// false the reported length of an `EOP` piece is reduced by 4.
    pub crc_stripped: bool,
    /// Deliver frames with frame errors instead of dropping them
    /// (`NETIF_F_RXALL`).
    pub accept_errors: bool,
    /// The 82576 SCTP checksum quirk (`IGB_RING_FLAG_RX_SCTP_CSUM`).
    pub sctp_csum_quirk: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            buffer_len: DEFAULT_BUFFER_LEN,
            crc_stripped: true,
            accept_errors: false,
            sctp_csum_quirk: false,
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
    /// The descriptor (and so the buffer the caller posted there).
    pub slot: Slot,
    /// Bytes written to the buffer (FCS excluded when known present).
    pub len: u16,
    /// This piece ends the frame (`EOP`). Fields below are only meaningful
    /// when set; a frame spanning buffers arrives as `eop == false` pieces
    /// then one `eop == true` piece.
    pub eop: bool,
    /// Status and error bits.
    pub status: RxStatErr,
    /// 802.1Q tag if `VP`.
    pub vlan: Option<u16>,
    /// Hardware checksum verdict (`igb_rx_checksum()`).
    pub checksum: RxChecksum,
    /// RSS hash (when `RXCSUM.PCSD` and the hash type is not `None`).
    pub rss: u32,
    /// RSS hash type (`igb_rx_hash()`).
    pub rss_type: RssType,
    /// Packet type bits (`E1000_RXDADV_PKTTYPE_*`, `wire::rx::pkt_type`).
    pub pkt_type: u16,
    /// A timestamp was taken for this frame (`TS` without `TSIP`).
    pub timestamped: bool,
}

/// Why a descriptor was consumed without delivering a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// A frame error on the `EOP` descriptor (`E1000_RXDEXT_ERR_FRAME_ERR_MASK`);
    /// the caller discards any pieces it collected for this frame.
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
/// 16-byte advanced descriptors whose doorbell is `RDT(index)`. The driver
/// is the producer of empty buffers; the hardware consumes them and writes
/// frames back.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    rdt: Reg<u32>,
    index: u8,
    opts: RxOptions,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=4096, multiple of 8) over `buf`
    /// for hardware queue `index`. Zeroes the descriptors so no stale `DD`
    /// is seen. The ring starts empty: post buffers with
    /// [`refill`](Self::refill).
    pub fn new(buf: D, regs: M, index: u8, count: u32, opts: RxOptions) -> Result<Self> {
        check_geometry(index, count)?;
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

    /// Hardware queue index (`reg_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn index(&self) -> u8 {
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
    /// Bus address of descriptor 0 (`RDBAL/RDBAH`).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next descriptor the caller fills (`next_to_use`).
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Next descriptor hardware will complete (`next_to_clean`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// Buffers posted to hardware and not yet consumed.
    #[inline(always)]
    #[must_use]
    pub const fn posted(&self) -> u32 {
        self.ring.len()
    }
    /// Descriptors the caller can still post (`igb_desc_unused()`).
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
    /// Change the options (the controller does this in `configure_rx`).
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

    /// Post buffers (`igb_alloc_rx_buffers()` without the allocation):
    /// writes the read-format descriptor for each address at the tail
    /// until the ring is full or `addrs` runs out. Returns how many were
    /// posted. Does not ring `RDT`; follow with
    /// [`ring_doorbell`](Self::ring_doorbell).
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

    /// Is a completed descriptor waiting at the head? One load and a
    /// compare (`staterr & E1000_RXD_STAT_DD`).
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

    /// Consume the descriptor at the head if the hardware has completed it
    /// (`igb_clean_rx_irq()` loop body). The caller re-posts the slot's
    /// buffer (or a new one) with [`post`](Self::post)/[`refill`](Self::refill).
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
        let se = wb.status_error;
        let eop = se.is_set(RxStatErr::EOP);
        if eop && se.is_frame_error() && !self.opts.accept_errors {
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::FrameError(se),
            });
        }
        let mut len = wb.length;
        if eop && !self.opts.crc_stripped {
            len = len.saturating_sub(4);
        }
        let rss_type = wb.rss_type();
        Some(Rx::Frame(RxFrame {
            slot,
            len,
            eop,
            status: se,
            vlan: se.is_set(RxStatErr::VP).then_some(wb.vlan),
            checksum: rx_checksum_verdict(se, wb.length, self.opts.sctp_csum_quirk),
            rss: if self.opts.rx_hash && rss_type != RssType::None {
                wb.rss
            } else {
                0
            },
            rss_type,
            pkt_type: wb.pkt_type(),
            timestamped: se.is_set(RxStatErr::TS) && !se.is_set(RxStatErr::TSIP),
        }))
    }

    /// Back to empty after a reset (`igb_clean_rx_ring()`). The caller
    /// re-posts its buffers.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory (a test device writes completions through it).
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Hand back the descriptor memory and the register handle (after
    /// the queue is disabled), for the caller to free or reuse.
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type TestHal = NopHal<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;
    type Q = RxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;

    fn queue(count: u32, opts: RxOptions) -> Q {
        RxQueue::new(
            HostDma::new(vec![0xffu8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
            opts,
        )
        .unwrap()
    }

    fn complete(q: &mut Q, slot: u32, se: u32, len: u16, vlan: u16, pkt_info: u16, rss: u32) {
        let wb = RxWriteback {
            pkt_info,
            hdr_info: 0,
            rss,
            status_error: RxStatErr(se),
            length: len,
            vlan,
        };
        q.buffer_mut().write_bytes(slot as usize * 16, &wb.encode());
    }

    #[test]
    fn refill_receive_cycle() {
        let hal = TestHal::new();
        let mut q = queue(64, RxOptions::default());
        assert!(!q.has_pending());
        let bufs: Vec<BusAddr> = (0..70).map(|i| BusAddr(0x20_0000 + i * 2048)).collect();
        assert_eq!(q.refill(bufs.iter().copied()), 63);
        assert_eq!(q.free(), 0);
        assert!(q.needs_doorbell());
        q.ring_doorbell(&hal);
        assert_eq!(q.mmio().word(rdt(0).offset), 63);
        assert_eq!(q.buffer().read_u64_le(5 * 16), 0x20_0000 + 5 * 2048);
        assert_eq!(q.buffer().read_u64_le(5 * 16 + 8), 0);
        assert!(q.receive(&hal).is_none());
        complete(
            &mut q,
            0,
            0x03 | 0x20 | 0x08,
            64,
            0x0123,
            0x0001 | (0x11 << 4),
            0xABCD,
        );
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => {
                assert_eq!(
                    (f.slot, f.len, f.vlan, f.checksum, f.rss),
                    (Slot(0), 64, Some(0x123), RxChecksum::Good, 0xABCD)
                );
                assert_eq!(f.rss_type, RssType::TcpIpv4);
                assert_eq!(f.pkt_type, 0x10 | 0x01);
                assert!(f.eop);
            }
            Rx::Dropped { .. } => panic!(),
        }
        assert_eq!(q.head(), Slot(1));
        assert!(q.post(bufs[0]));
        assert_eq!(q.tail(), Slot(0));
        q.ring_doorbell(&hal);
        assert_eq!(q.mmio().word(rdt(0).offset), 0);
    }

    #[test]
    fn multi_buffer_errors_and_options() {
        let hal = TestHal::new();
        let mut q = queue(
            64,
            RxOptions {
                crc_stripped: false,
                rx_hash: false,
                ..Default::default()
            },
        );
        q.refill((0..8).map(|i| BusAddr(0x1000 * (i + 1))));
        // A frame spanning slots 0 (no EOP) and 1 (EOP).
        complete(&mut q, 0, 0x01, 2048, 0, 0, 0);
        complete(&mut q, 1, 0x03, 104, 0, 0x0002, 0x55);
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => assert_eq!((f.len, f.eop), (2048, false)),
            Rx::Dropped { .. } => panic!(),
        }
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => assert_eq!((f.len, f.eop, f.rss), (100, true, 0)),
            Rx::Dropped { .. } => panic!(),
        }
        // CRC error on EOP: dropped.
        complete(&mut q, 2, 0x03 | 0x0100_0000, 64, 0, 0, 0);
        assert!(matches!(
            q.receive(&hal),
            Some(Rx::Dropped {
                slot: Slot(2),
                reason: RxDrop::FrameError(_)
            })
        ));
        // TCPE reported, not dropped.
        complete(&mut q, 3, 0x23 | 0x2000_0000, 68, 0, 0, 0);
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => assert_eq!((f.len, f.checksum, f.vlan), (64, RxChecksum::Bad, None)),
            Rx::Dropped { .. } => panic!(),
        }
        q.set_options(RxOptions {
            accept_errors: true,
            ..q.options()
        })
        .unwrap();
        complete(&mut q, 4, 0x03 | 0x8000_0000, 64, 0, 0, 0);
        assert!(matches!(q.receive(&hal), Some(Rx::Frame(_))));
        assert_eq!(q.receive(&hal), None);
        assert_eq!(q.posted(), 3);
        assert!(
            q.set_options(RxOptions {
                buffer_len: 1500,
                ..q.options()
            })
            .is_err()
        );
        assert_eq!(bsizepkt(2048), Some(2));
        assert_eq!(bsizepkt(3072), Some(3));
        assert_eq!(bsizepkt(128 * 1024), None);
        assert_eq!(bsizepkt(0), None);
        // timestamp: TS without TSIP
        complete(&mut q, 5, 0x03 | 0x10000, 64, 0, 0, 0);
        match q.receive(&hal).unwrap() {
            Rx::Frame(f) => assert!(f.timestamped),
            Rx::Dropped { .. } => panic!(),
        }
        q.reset();
        assert_eq!((q.head(), q.tail(), q.posted()), (Slot(0), Slot(0), 0));
    }
}
