//! The transmit data path: a descriptor ring over `DmaBuffer`, filled from
//! caller-provided `(BusAddr, len)` segments with advanced data (and
//! context) descriptors and reclaimed on `DD` (Linux `igb_main.c`:
//! `igb_xmit_frame_ring()`, `igb_tso()`, `igb_tx_csum()`,
//! `igb_tx_ctxtdesc()`, `igb_tx_map()`, `igb_maybe_stop_tx()`,
//! `igb_clean_tx_irq()`; 82576EB datasheet §7.2).
//!
//! Everything here is synchronous, `#[inline]`, never waits, never
//! formats. The caller owns the frame buffers: it maps them, hands in bus
//! addresses, and keeps the [`TxHandle`] each transmit returns until
//! [`TxQueue::reclaim`] says the hardware is done with those descriptors.
//! The driver never touches payload.
//!
//! ## Memory ordering
//!
//! [`TxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `TDT` store (Linux `dma_wmb()` in `igb_tx_map()` before
//! `writel(i, tx_ring->tail)`), and [`TxQueue::reclaim`] issues
//! [`Fence::DmaRead`](hw::Fence) after seeing `DD` and before trusting
//! anything else (Linux `smp_rmb()` in `igb_clean_tx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::{MAX_QUEUES, tdt};
use crate::wire::tx::{
    L4Type, MAX_PAYLEN, POPTS_IXSM, POPTS_TXSM, STATUS_OFFSET, TxCmd, TxContext, TxData,
    tx_desc_done,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IGB_MIN_TXD`.
pub const MIN_RING: u32 = 64;
/// `IGB_MAX_TXD`.
pub const MAX_RING: u32 = 4096;
/// `IGB_DEFAULT_TXD`.
pub const DEFAULT_RING: u32 = 256;
/// `REQ_TX_DESCRIPTOR_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 8;
/// Descriptor rings must be 128-byte aligned (`TDBAL`/`RDBAL` bits 6:0
/// are ignored; Linux's `dma_alloc_coherent` gives pages).
pub const RING_ALIGN: u64 = 128;
/// `IGB_MAX_DATA_PER_TXD`: the most one data descriptor carries (32 KiB).
pub const MAX_DATA_PER_TXD: u32 = 1 << 15;
/// `DESC_NEEDED`: `MAX_SKB_FRAGS + 4` (17 + 4) descriptors for a worst
/// case frame; `igb_tx_map()` stops the queue below this.
pub const DESC_NEEDED: u32 = 21;
/// `TX_WAKE_THRESHOLD`: `DESC_NEEDED * 2`, Linux restarts the queue once
/// this many descriptors are free.
pub const WAKE_THRESHOLD: u32 = DESC_NEEDED * 2;
/// `igb_xmit_frame_ring()`'s gap: "+ 2 desc gap to keep tail from
/// touching head, + 1 desc for context descriptor".
pub const GAP: u32 = 3;

pub use hw::Segment;

/// Hardware offload for one frame (Linux `IGB_TX_FLAGS_CSUM` / `_TSO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None.
    #[default]
    None,
    /// Insert one L4 checksum (`igb_tx_csum()`).
    Checksum {
        /// Network header offset (`skb_network_offset`).
        l3_offset: u8,
        /// Transport header offset (`skb_checksum_start_offset`).
        l4_offset: u8,
        /// The transport protocol (from `skb->csum_offset`).
        l4: L4Type,
    },
    /// TCP segmentation (`igb_tso()`).
    Tso(Tso),
}

/// TSO parameters, as `igb_tso()` derives them from the headers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tso {
    /// IPv4 (insert the IP checksum too) or IPv6.
    pub ipv4: bool,
    /// Network header offset.
    pub l3_offset: u8,
    /// Transport header offset.
    pub l4_offset: u8,
    /// Total header length (`hdr_len`): `l4_offset + tcp header`.
    pub hdr_len: u8,
    /// Segment size (`gso_size`).
    pub mss: u16,
}

/// Per-frame options (Linux `tx_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Insert this 802.1Q tag (`IGB_TX_FLAGS_VLAN`).
    pub vlan: Option<u16>,
    /// Do not append the FCS (`skb->no_fcs`).
    pub no_fcs: bool,
    /// Request a hardware timestamp (`IGB_TX_FLAGS_TSTAMP`).
    pub timestamp: bool,
    /// Offload.
    pub offload: Offload,
}

/// Limits the controller derives after reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxLimits {
    /// Largest data chunk per descriptor (`IGB_MAX_DATA_PER_TXD`).
    pub max_per_txd: u32,
    /// Context index to stamp on descriptors (`IGB_RING_FLAG_TX_CTX_IDX`:
    /// the 82575 needs a unique index per ring; `None` elsewhere).
    pub ctx_idx: Option<u8>,
}

impl Default for TxLimits {
    fn default() -> Self {
        Self {
            max_per_txd: MAX_DATA_PER_TXD,
            ctx_idx: None,
        }
    }
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (a context descriptor if one was written).
    pub first: Slot,
    /// Last descriptor: the one with `EOP` and `RS`, whose `DD` means the
    /// whole frame is done (`tx_buffer->next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`igb_maybe_stop_tx()`): the caller
    /// should reclaim and retry (Linux stops the queue until
    /// `TX_WAKE_THRESHOLD` are free).
    RingFull {
        /// Data descriptors the frame needs plus the three-slot gap.
        need: u32,
        /// Descriptors free.
        free: u32,
    },
    /// The frame or its parameters are invalid.
    Invalid(Invalid),
}

impl From<Invalid> for TxError {
    fn from(i: Invalid) -> Self {
        TxError::Invalid(i)
    }
}

/// A transmit descriptor ring and its tail register: a [`DescRing`] of
/// 16-byte descriptors whose doorbell is `TDT(index)`.
pub struct TxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    tdt: Reg<u32>,
    index: u8,
    limits: TxLimits,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// A ring of `count` descriptors (64..=4096, multiple of 8) over `buf`
    /// for hardware queue `index` (0..16). `regs` is a handle to BAR0; the
    /// queue only touches `TDT(index)`. Zeroes the descriptors.
    pub fn new(buf: D, regs: M, index: u8, count: u32) -> Result<Self> {
        check_geometry(index, count)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            tdt: tdt(usize::from(index)),
            index,
            limits: TxLimits::default(),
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
    /// Bytes of descriptor memory (`TDLEN`).
    #[inline(always)]
    #[must_use]
    pub fn len_bytes(&self) -> u32 {
        self.ring.len_bytes() as u32
    }
    /// Bus address of descriptor 0 (`TDBAL/TDBAH`).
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
    /// Oldest descriptor not reclaimed (`next_to_clean`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// `igb_desc_unused()`.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Descriptors handed to hardware and not reclaimed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// Current limits.
    #[inline(always)]
    #[must_use]
    pub const fn limits(&self) -> TxLimits {
        self.limits
    }
    /// Set the limits (the controller does this in `configure_tx`).
    pub fn set_limits(&mut self, limits: TxLimits) {
        self.limits = limits;
    }
    /// Has the tail moved since the last `TDT` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Data descriptors a frame needs (`TXD_USE_COUNT` over the head and
    /// every fragment); the context descriptor and the gap are added by
    /// [`enqueue`](Self::enqueue).
    #[inline]
    #[must_use]
    pub fn data_descriptors_needed(&self, segments: impl Iterator<Item = Segment>) -> u32 {
        data_descriptors_needed(segments, self.limits.max_per_txd)
    }

    /// Write the descriptors for one frame without ringing the doorbell
    /// (Linux `igb_xmit_frame_ring()` with `xmit_more`). Follow with
    /// [`ring_doorbell`](Self::ring_doorbell), or use [`transmit`](Self::transmit).
    ///
    /// `segments` is walked twice (once to count), hence `Clone`. Fails
    /// with [`TxError::RingFull`] if fewer than `count + 3` descriptors are
    /// free (`igb_maybe_stop_tx(tx_ring, count + 3)`).
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let count = self.data_descriptors_needed(segments.clone());
        let free = self.ring.free();
        if free < count + GAP {
            return Err(TxError::RingFull {
                need: count + GAP,
                free,
            });
        }
        let total: u64 = segments.clone().map(|s| u64::from(s.len)).sum();
        if total == 0 {
            return Err(Invalid::EmptyFrame.into());
        }
        let idx = self.limits.ctx_idx.unwrap_or(0);
        let vlan = flags.vlan.unwrap_or(0);
        let first = self.ring.tail();
        // igb_tso() / igb_tx_csum(): the context descriptor, and what it
        // implies for the data descriptors.
        let mut cmd = TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::IFCS, 1);
        if flags.vlan.is_some() {
            cmd = cmd.with(TxCmd::VLE, 1);
        }
        if flags.no_fcs {
            cmd = cmd.without(TxCmd::IFCS);
        }
        let mut popts = 0u8;
        let mut hdr_len = 0u32;
        let ctx = match flags.offload {
            Offload::None => flags
                .vlan
                .map(|v| TxContext::checksum(0, 0, L4Type::Udp, v)),
            Offload::Checksum {
                l3_offset,
                l4_offset,
                l4,
            } => {
                popts |= POPTS_TXSM;
                Some(TxContext::checksum(l3_offset, l4_offset, l4, vlan))
            }
            Offload::Tso(t) => {
                popts |= POPTS_TXSM;
                if t.ipv4 {
                    popts |= POPTS_IXSM;
                }
                cmd = cmd.with(TxCmd::TSE, 1);
                hdr_len = u32::from(t.hdr_len);
                Some(TxContext::tso(
                    t.ipv4,
                    t.l3_offset,
                    t.l4_offset,
                    t.hdr_len,
                    t.mss,
                    vlan,
                ))
            }
        };
        let paylen = u32::try_from(total)
            .ok()
            .and_then(|t| t.checked_sub(hdr_len))
            .filter(|p| *p <= MAX_PAYLEN)
            .ok_or(Invalid::PayloadTooLong(
                u32::try_from(total).unwrap_or(u32::MAX),
            ))?;
        if let Some(mut c) = ctx {
            c.idx = idx;
            // the context descriptor itself is not a data descriptor; the
            // "+ 1 desc for context descriptor" of the gap pays for it.
            let slot = self.ring.claim().unwrap_or(first);
            self.ring.write(slot, &c.encode());
        }
        // igb_tx_map(): one descriptor per chunk of each segment. The first
        // carries olinfo_status (PAYLEN, POPTS, IDX); later ones zero it.
        let max = self.limits.max_per_txd.clamp(1, 0xFFFF);
        let mut last = first;
        let mut first_data = true;
        for seg in segments {
            let mut off = 0u32;
            while off < seg.len {
                let size = (seg.len - off).min(max);
                let slot = self.ring.claim().unwrap_or(first);
                let d = TxData {
                    addr: seg.addr.offset(u64::from(off)).0,
                    len: size as u16,
                    tstamp: flags.timestamp,
                    tstamp_reg: 0,
                    timer1: false,
                    cmd,
                    idx: if first_data { idx } else { 0 },
                    popts: if first_data { popts } else { 0 },
                    paylen: if first_data { paylen } else { 0 },
                };
                self.ring.write(slot, &d.encode());
                last = slot;
                first_data = false;
                off += size;
            }
        }
        // write last descriptor with RS and EOP bits (IGB_TXD_DCMD)
        let off = self.ring.offset(last) + 11;
        let byte =
            self.ring.buffer().read_u8(off) | TxCmd(0).with(TxCmd::EOP, 1).with(TxCmd::RS, 1).0;
        self.ring.buffer_mut().write_u8(off, byte);
        self.ring.buffer().sync_for_device(off, 1);
        let count = self
            .ring
            .tail()
            .0
            .wrapping_sub(first.0)
            .wrapping_add(self.ring.size())
            % self.ring.size();
        Ok(TxHandle { first, last, count })
    }

    /// Publish the tail: fence, one 32-bit store to `TDT`
    /// (`writel(i, tx_ring->tail)`).
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.ring.ring_doorbell(hal, &self.regs, self.tdt);
    }

    /// [`enqueue`](Self::enqueue) then [`ring_doorbell`](Self::ring_doorbell).
    #[inline]
    pub fn transmit<B: Barrier + ?Sized, I>(
        &mut self,
        hal: &B,
        segments: I,
        flags: TxFlags,
    ) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let h = self.enqueue(segments, flags)?;
        self.ring_doorbell(hal);
        Ok(h)
    }

    /// Has the hardware finished `handle` (`DD` in `wb.status` of its last
    /// descriptor)? One load and a compare, then a `DmaRead` fence if set.
    #[inline]
    #[must_use]
    pub fn is_done<B: Barrier + ?Sized>(&self, hal: &B, handle: &TxHandle) -> bool {
        let off = self.ring.offset(handle.last) + STATUS_OFFSET;
        let buf = self.ring.buffer();
        buf.sync_for_cpu(off, 4);
        let done = buf.read_u32_le(off) & crate::wire::tx::STAT_DD != 0;
        if done {
            hal.fence(Fence::DmaRead);
        }
        done
    }

    /// Reclaim `handle` if it is done: advances the head past its
    /// descriptors (`igb_clean_tx_irq()`). Handles must be reclaimed in
    /// transmit order; `handle.first` must be the current head.
    #[inline]
    pub fn reclaim<B: Barrier + ?Sized>(&mut self, hal: &B, handle: &TxHandle) -> bool {
        if handle.first != self.ring.head() || !self.is_done(hal, handle) {
            return false;
        }
        for _ in 0..handle.count {
            let _ = self.ring.pop();
        }
        true
    }

    /// `igb_clean_tx_irq()`'s wake condition: enough room to restart a
    /// stopped queue.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= WAKE_THRESHOLD
    }

    /// Back to empty after a reset (`igb_clean_tx_ring()`).
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory (a test device writes `DD` through it).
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
    /// Is descriptor `slot` written back as done (for tests)?
    pub fn desc_done(&self, slot: Slot) -> bool {
        let mut d = [0u8; DESC_SIZE];
        self.ring
            .buffer()
            .read_bytes(self.ring.offset(slot), &mut d);
        tx_desc_done(&d)
    }
}

/// `TXD_USE_COUNT` summed over the segments: `Σ ceil(len / limit)`.
#[inline]
#[must_use]
pub fn data_descriptors_needed(segments: impl Iterator<Item = Segment>, max_per_txd: u32) -> u32 {
    let max = max_per_txd.clamp(1, 0xFFFF);
    let mut n = 0;
    for s in segments {
        n += s.len.div_ceil(max);
    }
    n
}

/// The queue index and descriptor count a Tx or Rx ring may have
/// (`IGB_MIN_TXD..=IGB_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`); the
/// buffer itself is checked by [`DescRing::new`].
pub(crate) fn check_geometry(index: u8, count: u32) -> Result<(), Invalid> {
    if usize::from(index) >= MAX_QUEUES {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=MAX_RING).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
        return Err(Invalid::RingSize(count));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use crate::wire::tx::{TxDescKind, tx_desc_kind, tx_desc_set_done};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = TxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;
    type TestHal = NopHal<ArrayMmio<0x4000>, HostDma<Vec<u8>>>;

    fn queue(count: u32) -> Q {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
        )
        .unwrap()
    }

    fn desc(q: &Q, i: u32) -> [u8; 16] {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(i as usize * 16, &mut d);
        d
    }

    fn complete(q: &mut Q, slot: Slot) {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(slot.offset(16), &mut d);
        tx_desc_set_done(&mut d);
        q.buffer_mut().write_bytes(slot.offset(16), &d);
    }

    #[test]
    fn rejects_bad_rings() {
        let bad = |count, len, addr| {
            Q::new(
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                ArrayMmio::new(),
                0,
                count,
            )
            .err()
            .unwrap()
        };
        assert!(matches!(
            bad(60, 4096, 0x1000),
            Error::Invalid(Invalid::RingSize(60))
        ));
        assert!(matches!(
            bad(8192, 65536 * 2, 0x1000),
            Error::Invalid(Invalid::RingSize(8192))
        ));
        assert!(matches!(
            bad(64, 512, 0x1000),
            Error::Invalid(Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            })
        ));
        assert!(matches!(
            bad(64, 1024, 0x1040),
            Error::Invalid(Invalid::BufferMisaligned { align: 128 })
        ));
        assert!(matches!(
            Q::new(
                HostDma::new(vec![0u8; 1024], BusAddr(0x1000)),
                ArrayMmio::new(),
                16,
                64
            ),
            Err(Error::Invalid(Invalid::QueueIndex(16)))
        ));
    }

    #[test]
    fn plain_frame_fills_descriptors_like_igb_tx_map() {
        let hal = TestHal::new();
        let mut q = queue(64);
        q.set_limits(TxLimits {
            max_per_txd: 100,
            ctx_idx: None,
        });
        let segs = [
            Segment::new(BusAddr(0x2000), 150),
            Segment::new(BusAddr(0x3000), 60),
        ];
        assert_eq!(q.data_descriptors_needed(segs.iter().copied()), 3);
        let h = q
            .transmit(&hal, segs.iter().copied(), TxFlags::default())
            .unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(2), 3));
        assert_eq!(q.tail(), Slot(3));
        assert_eq!(q.mmio().word(tdt(0).offset), 3);
        let d0 = TxData::decode(&desc(&q, 0));
        assert_eq!(
            (d0.addr, d0.len, d0.paylen, d0.popts),
            (0x2000, 100, 210, 0)
        );
        assert!(
            d0.cmd.is_set(TxCmd::DEXT) && d0.cmd.is_set(TxCmd::IFCS) && !d0.cmd.is_set(TxCmd::EOP)
        );
        let d1 = TxData::decode(&desc(&q, 1));
        assert_eq!((d1.addr, d1.len, d1.paylen), (0x2064, 50, 0));
        let d2 = TxData::decode(&desc(&q, 2));
        assert_eq!((d2.addr, d2.len), (0x3000, 60));
        assert!(
            d2.cmd.is_set(TxCmd::EOP) && d2.cmd.is_set(TxCmd::RS) && d2.cmd.is_set(TxCmd::IFCS)
        );
        assert_eq!(tx_desc_kind(&desc(&q, 2)), TxDescKind::Data);
        assert!(!q.reclaim(&hal, &h));
        complete(&mut q, Slot(2));
        assert!(q.desc_done(Slot(2)));
        assert!(q.reclaim(&hal, &h));
        assert_eq!((q.head(), q.in_flight()), (Slot(3), 0));
    }

    #[test]
    fn offloads_write_context_then_data() {
        let hal = TestHal::new();
        let mut q = queue(64);
        let segs = [Segment::new(BusAddr(0x2000), 1000)];
        let flags = TxFlags {
            vlan: Some(0x123),
            offload: Offload::Checksum {
                l3_offset: 14,
                l4_offset: 34,
                l4: L4Type::Tcp,
            },
            ..Default::default()
        };
        let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(1), 2));
        assert_eq!(tx_desc_kind(&desc(&q, 0)), TxDescKind::Context);
        let c = TxContext::decode(&desc(&q, 0));
        assert_eq!(
            (c.maclen, c.iplen, c.l4, c.vlan),
            (14, 20, L4Type::Tcp, 0x123)
        );
        let d = TxData::decode(&desc(&q, 1));
        assert_eq!((d.len, d.popts, d.paylen), (1000, POPTS_TXSM, 1000));
        assert!(d.cmd.is_set(TxCmd::VLE) && d.cmd.is_set(TxCmd::EOP) && d.cmd.is_set(TxCmd::RS));
        // TSO: paylen = total - hdr_len, IXSM for IPv4, TSE on the data descriptors.
        let tso = TxFlags {
            offload: Offload::Tso(Tso {
                ipv4: true,
                l3_offset: 14,
                l4_offset: 34,
                hdr_len: 54,
                mss: 1448,
            }),
            ..Default::default()
        };
        let segs = [
            Segment::new(BusAddr(0x4000), 54),
            Segment::new(BusAddr(0x5000), 40000),
        ];
        let h = q.transmit(&hal, segs.iter().copied(), tso).unwrap();
        assert_eq!(h.count, 4); // ctx + 54 + 32768 + 7232
        let c = TxContext::decode(&desc(&q, h.first.0));
        assert_eq!(
            (c.l4len, c.mss, c.ipv4, c.l4),
            (20, 1448, true, L4Type::Tcp)
        );
        let d = TxData::decode(&desc(&q, h.first.0 + 1));
        assert_eq!((d.popts, d.paylen), (POPTS_TXSM | POPTS_IXSM, 40000));
        assert!(d.cmd.is_set(TxCmd::TSE));
        let d3 = TxData::decode(&desc(&q, h.first.0 + 3));
        assert_eq!(d3.len, 7232);
        // VLAN alone still writes a context descriptor (igb_tx_csum no_csum path).
        let h = q
            .transmit(
                &hal,
                [Segment::new(BusAddr(0x6000), 60)].iter().copied(),
                TxFlags {
                    vlan: Some(5),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(h.count, 2);
        assert_eq!(TxContext::decode(&desc(&q, h.first.0)).vlan, 5);
        assert_eq!(TxData::decode(&desc(&q, h.last.0)).popts, 0);
        // 82575 context index.
        q.set_limits(TxLimits {
            ctx_idx: Some(3),
            ..TxLimits::default()
        });
        let h = q
            .transmit(
                &hal,
                [Segment::new(BusAddr(0x6000), 60)].iter().copied(),
                flags,
            )
            .unwrap();
        assert_eq!(TxContext::decode(&desc(&q, h.first.0)).idx, 3);
        assert_eq!(TxData::decode(&desc(&q, h.last.0)).idx, 3);
    }

    #[test]
    fn ring_full_gap_and_errors() {
        let hal = TestHal::new();
        let mut q = queue(64);
        let seg = [Segment::new(BusAddr(0x2000), 60)];
        let mut handles = Vec::new();
        loop {
            match q.transmit(&hal, seg.iter().copied(), TxFlags::default()) {
                Ok(h) => handles.push(h),
                Err(TxError::RingFull { need, free }) => {
                    assert_eq!(need, 4);
                    assert!(free < 4);
                    break;
                }
                Err(e) => panic!("{e:?}"),
            }
        }
        assert_eq!(handles.len(), 60);
        assert!(!q.should_wake());
        complete(&mut q, handles[1].last);
        assert!(!q.reclaim(&hal, &handles[1]));
        complete(&mut q, handles[0].last);
        assert!(q.reclaim(&hal, &handles[0]));
        assert!(q.reclaim(&hal, &handles[1]));
        assert!(
            q.transmit(&hal, seg.iter().copied(), TxFlags::default())
                .is_ok()
        );
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 0)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
        q.reset();
        assert_eq!((q.head(), q.tail(), q.free()), (Slot(0), Slot(0), 63));
        // payload beyond 18 bits
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 1 << 18)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::PayloadTooLong(_)))
        ));
        // no_fcs clears IFCS
        let h = q
            .transmit(
                &hal,
                seg.iter().copied(),
                TxFlags {
                    no_fcs: true,
                    timestamp: true,
                    ..Default::default()
                },
            )
            .unwrap();
        let d = TxData::decode(&desc(&q, h.last.0));
        assert!(!d.cmd.is_set(TxCmd::IFCS) && d.tstamp);
    }
}
