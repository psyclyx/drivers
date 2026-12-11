//! The receive data path: a descriptor ring over `DmaBuffer`, refilled
//! with caller-provided buffer addresses and drained as the hardware
//! writes back (Linux `igc_main.c`: `igc_alloc_rx_buffers()`,
//! `igc_clean_rx_irq()`, `igc_is_non_eop()`, `igc_cleanup_headers()`,
//! `igc_process_skb_fields()`, `igc_rx_checksum()`, `igc_rx_hash()`,
//! `igc_rx_vlan()`).
//!
//! Differences from `igb::rx`, all Linux's: a descriptor is complete
//! when its `length` is non-zero (not on `DD`); only `RXE` drops a frame;
//! a `TSIP` descriptor's buffer begins with a 16-byte timestamp header
//! ([`RxFrame::data_offset`], [`crate::wire::RxTimestamps`]).
//!
//! ## Memory ordering
//!
//! [`RxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `RDT` store (`wmb()` in `igc_alloc_rx_buffers()`);
//! [`RxQueue::receive`] issues [`Fence::DmaRead`](hw::Fence) after
//! seeing a length and before reading the rest (`dma_rmb()` in
//! `igc_clean_rx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Error, Invalid};
use crate::regs::rdt;
use crate::tx::{RING_ALIGN, check_geometry};
use crate::wire::rx::{
    LENGTH_OFFSET, RssType, RxChecksum, RxStatErr, RxWriteback, TS_HDR_LEN, has_hash,
    is_frame_error, rx_checksum_verdict, rx_read_desc,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IGC_RXBUFFER_2048`.
pub const DEFAULT_BUFFER_LEN: u32 = 2048;
/// `IGC_RXBUFFER_3072` (`ring_uses_large_buffer`, XDP).
pub const LARGE_BUFFER_LEN: u32 = 3072;
/// `IGC_RX_HDR_LEN`: what `SRRCTL.BSIZEHDR` is given.
pub const HDR_LEN: u32 = 256;
/// `IGC_RX_BUFFER_WRITE`: Linux re-posts buffers sixteen at a time ("one
/// at a time is too slow"); a hint for callers batching `post`.
pub const BUFFER_WRITE: u32 = 16;

/// What the ring must know about delivery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxOptions {
    /// Buffer size (`SRRCTL.BSIZEPKT`, 1 KiB granularity).
    pub buffer_len: u32,
    /// Deliver frames with `RXE` (`NETIF_F_RXALL`).
    pub accept_errors: bool,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
    /// Report stripped VLAN tags (`NETIF_F_HW_VLAN_CTAG_RX`).
    pub vlan_strip: bool,
}

impl Default for RxOptions {
    fn default() -> Self {
        Self {
            buffer_len: DEFAULT_BUFFER_LEN,
            accept_errors: false,
            rx_csum: true,
            rx_hash: true,
            vlan_strip: true,
        }
    }
}

/// `IGC_SRRCTL_BSIZEPKT`: a multiple of 1 KiB, 1..=127 KiB.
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
    /// Where the frame bytes start in the buffer: 0, or 16 behind an
    /// inline timestamp (`TSIP`).
    pub data_offset: u16,
    /// Frame bytes from `data_offset` (the FCS is stripped by `SECRC`).
    pub len: u16,
    /// This piece ends the frame (`EOP`); the fields below are meaningful
    /// only then.
    pub eop: bool,
    /// Status and error bits.
    pub status: RxStatErr,
    /// The stripped 802.1Q tag (`VP`, with VLAN stripping on).
    pub vlan: Option<u16>,
    /// Checksum verdict (`igc_rx_checksum()`), `None` with `rx_csum` off.
    pub checksum: RxChecksum,
    /// RSS hash (`igc_rx_hash()`), 0 with `rx_hash` off or no hash type.
    pub rss: u32,
    /// RSS hash type.
    pub rss_type: RssType,
    /// Packet type bits (`wire::rx::pkt_type`).
    pub pkt_type: u16,
    /// The buffer starts with an [`RxTimestamps`](crate::wire::RxTimestamps)
    /// header (`TSIP`).
    pub timestamped: bool,
}

/// Why a descriptor carried nothing to deliver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// `RXE` on the `EOP` descriptor (`igc_cleanup_headers()`); discard any
    /// pieces collected for this frame.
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

/// A receive ring and its tail register: a [`DescRing`] of 16-byte
/// advanced descriptors whose doorbell is `RDT(index)`.
pub struct RxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    rdt: Reg<u32>,
    index: u8,
    opts: RxOptions,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// A ring of `count` descriptors (64..=4096, a multiple of 8) over
    /// `buf` for queue `index` (0..4). The ring starts empty; the
    /// descriptors are zeroed when
    /// [`configure_rx_ring`](crate::ctrl::Controller::configure_rx_ring) hands
    /// the ring to the device, behind its `DmaWrite` fence.
    pub fn new(buf: D, regs: M, index: u8, count: u32, opts: RxOptions) -> Result<Self, Error> {
        check_geometry(index, count)?;
        bsizepkt(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        let ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        Ok(Self {
            ring,
            regs,
            rdt: rdt(usize::from(index)),
            index,
            opts,
        })
    }

    /// Hardware queue index.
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
    /// Bus address of descriptor 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next descriptor to post (`next_to_use`).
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
    /// Descriptors that can still be posted (`igc_desc_unused()`).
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
    /// Change the options (the controller does this when configuring).
    pub fn set_options(&mut self, opts: RxOptions) -> Result<(), Error> {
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

    /// Post buffers (`igc_alloc_rx_buffers()` without the allocation): a
    /// read descriptor per address at the tail, its write-back length
    /// zero, until the ring or `addrs` runs out. Returns how many. Follow
    /// with [`ring_doorbell`](Self::ring_doorbell).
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

    /// Post one buffer; `false` if the ring is full.
    #[inline]
    pub fn post(&mut self, addr: BusAddr) -> bool {
        self.refill(core::iter::once(addr)) == 1
    }

    /// Publish the tail: fence, one 32-bit store to `RDT`.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.ring.ring_doorbell(hal, &self.regs, self.rdt);
    }

    /// Is a written-back descriptor waiting at the head? One 16-bit load
    /// (`size = le16_to_cpu(rx_desc->wb.upper.length); if (!size) break;`).
    #[inline(always)]
    #[must_use]
    pub fn has_pending(&self) -> bool {
        if self.ring.is_empty() {
            return false;
        }
        let at = self.ring.offset(self.ring.head()) + LENGTH_OFFSET;
        let buf = self.ring.buffer();
        buf.sync_for_cpu(at, 2);
        buf.read_u16_le(at) != 0
    }

    /// Consume the descriptor at the head if written back (the loop body
    /// of `igc_clean_rx_irq()`). The caller re-posts the slot's buffer.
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
        if eop && is_frame_error(se) && !self.opts.accept_errors {
            return Some(Rx::Dropped {
                slot,
                reason: RxDrop::FrameError(se),
            });
        }
        let timestamped = se.is_set(RxStatErr::TSIP);
        let (data_offset, len) = if timestamped {
            (TS_HDR_LEN, wb.length.saturating_sub(TS_HDR_LEN))
        } else {
            (0, wb.length)
        };
        let rss_type = wb.rss_type();
        Some(Rx::Frame(RxFrame {
            slot,
            data_offset,
            len,
            eop,
            status: se,
            vlan: (self.opts.vlan_strip && se.is_set(RxStatErr::VP)).then_some(wb.vlan),
            checksum: if self.opts.rx_csum {
                rx_checksum_verdict(se)
            } else {
                RxChecksum::None
            },
            rss: if self.opts.rx_hash && has_hash(rss_type) {
                wb.rss
            } else {
                0
            },
            rss_type,
            pkt_type: wb.pkt_type(),
            timestamped,
        }))
    }

    /// Back to empty (`igc_clean_rx_ring()`); the caller re-posts.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// Give the descriptor memory back (the caller frees or reuses it after
    /// the queue is disabled in hardware).
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    fn queue(opts: RxOptions) -> RxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>> {
        RxQueue::new(
            HostDma::new(vec![0xffu8; 64 * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            64,
            opts,
        )
        .unwrap()
    }

    fn complete(
        q: &mut RxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>>,
        slot: u32,
        se: u32,
        len: u16,
        vlan: u16,
        pkt_info: u16,
        rss: u32,
    ) {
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
        let hal = NopHal::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new();
        let mut q = queue(RxOptions::default());
        assert!(!q.has_pending());
        let bufs: Vec<BusAddr> = (0..70).map(|i| BusAddr(0x20_0000 + i * 2048)).collect();
        assert_eq!(q.refill(bufs.iter().copied()), 63);
        q.ring_doorbell(&hal);
        assert_eq!(q.mmio().word(rdt(0).offset), 63);
        assert!(
            q.receive(&hal).is_none(),
            "posted descriptors read as empty"
        );
        complete(
            &mut q,
            0,
            0x03 | 0x20 | 0x08,
            64,
            0x0123,
            0x0001 | (0x11 << 4),
            0xABCD,
        );
        let Some(Rx::Frame(f)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(
            (f.slot, f.len, f.vlan, f.checksum, f.rss),
            (Slot(0), 64, Some(0x123), RxChecksum::Good, 0xABCD)
        );
        assert_eq!(
            (f.rss_type, f.pkt_type, f.data_offset),
            (RssType::TcpIpv4, 0x11, 0)
        );
        assert!(q.post(bufs[0]));
        q.ring_doorbell(&hal);
        assert_eq!(q.mmio().word(rdt(0).offset), 0);
    }

    #[test]
    fn length_not_dd_decides_and_errors() {
        let hal = NopHal::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new();
        let mut q = queue(RxOptions {
            rx_hash: false,
            vlan_strip: false,
            ..RxOptions::default()
        });
        q.refill((0..8).map(|i| BusAddr(0x1000 * (i + 1))));
        // DD without a length is not a completion (Linux tests the length).
        complete(&mut q, 0, 0x03, 0, 0, 0, 0);
        assert!(q.receive(&hal).is_none());
        complete(&mut q, 0, 0x01, 2048, 0, 0, 0);
        complete(&mut q, 1, 0x0B | 0x8000, 116, 7, 0x2, 0x55);
        let Some(Rx::Frame(piece)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!((piece.len, piece.eop), (2048, false));
        let Some(Rx::Frame(last)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(
            (last.len, last.eop, last.rss, last.vlan),
            (100, true, 0, None)
        );
        assert!(last.timestamped && last.data_offset == 16);
        // RXE drops; L4E does not.
        complete(&mut q, 2, 0x03 | 0x8000_0000, 64, 0, 0, 0);
        assert!(matches!(
            q.receive(&hal),
            Some(Rx::Dropped { slot: Slot(2), .. })
        ));
        complete(&mut q, 3, 0x23 | 0x2000_0000, 64, 0, 0, 0);
        let Some(Rx::Frame(bad)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(bad.checksum, RxChecksum::Bad);
        q.set_options(RxOptions {
            accept_errors: true,
            rx_csum: false,
            ..q.options()
        })
        .unwrap();
        complete(&mut q, 4, 0x23 | 0x8000_0000, 64, 0, 0, 0);
        let Some(Rx::Frame(raw)) = q.receive(&hal) else {
            panic!()
        };
        assert_eq!(raw.checksum, RxChecksum::None);
        assert!(
            q.set_options(RxOptions {
                buffer_len: 1500,
                ..q.options()
            })
            .is_err()
        );
        assert_eq!(
            (bsizepkt(2048), bsizepkt(3072), bsizepkt(0)),
            (Some(2), Some(3), None)
        );
        q.reset();
        assert_eq!((q.head(), q.tail(), q.posted()), (Slot(0), Slot(0), 0));
    }
}
