//! The transmit data path: a descriptor ring over `DmaBuffer`, filled from
//! caller-provided `(BusAddr, len)` segments with advanced data (and
//! context) descriptors and reclaimed on `DD` (Linux `ixgbe_main.c`:
//! `ixgbe_xmit_frame_ring()`, `ixgbe_tso()`, `ixgbe_tx_csum()`,
//! `ixgbe_tx_cmd_type()`, `ixgbe_tx_olinfo_status()`, `ixgbe_tx_map()`,
//! `ixgbe_maybe_stop_tx()`, `ixgbe_clean_tx_irq()`; `ixgbe_lib.c`
//! `ixgbe_tx_ctxtdesc()`; 82599 datasheet §7.2).
//!
//! Everything here is synchronous, `#[inline]`, never waits, never
//! formats. The caller owns the frame buffers: it maps them, hands in bus
//! addresses, and keeps the [`TxHandle`] each transmit returns until
//! [`TxQueue::reclaim`] says the hardware is done. The driver never
//! touches payload.
//!
//! ## Memory ordering
//!
//! [`TxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `TDT` store (Linux `wmb()` in `ixgbe_tx_map()` before
//! `writel(i, tx_ring->tail)`); [`TxQueue::is_done`] issues
//! [`Fence::DmaRead`](hw::Fence) after seeing `DD` (`smp_rmb()` in
//! `ixgbe_clean_tx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::{MAX_TX_QUEUES, tdt};
use crate::wire::tx::{
    L4Type, MAX_PAYLEN, POPTS_IXSM, POPTS_TXSM, STAT_DD, STATUS_OFFSET, TxCmd, TxContext, TxData,
    tx_desc_done,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IXGBE_MIN_TXD`.
pub const MIN_RING: u32 = 64;
/// `IXGBE_DEFAULT_TXD`.
pub const DEFAULT_RING: u32 = 512;
/// `IXGBE_REQ_TX_DESCRIPTOR_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 8;
/// Descriptor rings must be 128-byte aligned (`TDBAL`/`RDBAL` bits 6:0
/// are ignored).
pub const RING_ALIGN: u64 = 128;
/// `IXGBE_MAX_DATA_PER_TXD`: the most one data descriptor carries
/// (`1 << IXGBE_MAX_TXD_PWR`, 16 KiB).
pub const MAX_DATA_PER_TXD: u32 = 1 << 14;
/// `DESC_NEEDED`: `MAX_SKB_FRAGS + 4` (17 + 4).
pub const DESC_NEEDED: u32 = 21;
/// `TX_WAKE_THRESHOLD`: `DESC_NEEDED * 2`.
pub const WAKE_THRESHOLD: u32 = DESC_NEEDED * 2;
/// `ixgbe_xmit_frame_ring()`'s gap: "+ 1 desc for context descriptor,
/// + 2 desc gap to keep tail from touching head".
pub const GAP: u32 = 3;

pub use hw::Segment;

/// Hardware offload for one frame (Linux `IXGBE_TX_FLAGS_CSUM` / `_TSO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None.
    #[default]
    None,
    /// Insert one L4 checksum (`ixgbe_tx_csum()`).
    Checksum {
        /// Network header offset (`skb_network_offset`).
        l3_offset: u8,
        /// Transport header offset (`skb_checksum_start_offset`).
        l4_offset: u8,
        /// The transport protocol (from `skb->csum_offset`).
        l4: L4Type,
    },
    /// TCP segmentation (`ixgbe_tso()`).
    Tso(Tso),
}

/// TSO parameters, as `ixgbe_tso()` derives them from the headers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tso {
    /// IPv4 (insert the IP checksum too, `IXGBE_TX_FLAGS_IPV4`) or IPv6.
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
    /// Insert this 802.1Q tag (`IXGBE_TX_FLAGS_HW_VLAN`).
    pub vlan: Option<u16>,
    /// Do not append the FCS (`skb->no_fcs`).
    pub no_fcs: bool,
    /// Request a hardware timestamp (`IXGBE_TX_FLAGS_TSTAMP`).
    pub timestamp: bool,
    /// Offload.
    pub offload: Offload,
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (a context descriptor if one was written).
    pub first: Slot,
    /// Last descriptor: the one with `EOP` and `RS` (`next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`ixgbe_maybe_stop_tx()`): reclaim and
    /// retry (Linux stops the queue until `TX_WAKE_THRESHOLD` are free).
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

/// A queue's indices, to move it between contexts or processes as its
/// buffer plus this (`DescRing::restore`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// Oldest descriptor not released.
    pub head: u32,
    /// The tail last stored to the doorbell.
    pub rung: u32,
    /// Next descriptor to fill.
    pub tail: u32,
}

/// A transmit descriptor ring and its tail register: a [`DescRing`] of
/// 16-byte descriptors whose doorbell is `TDT(index)`.
pub struct TxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    tdt: Reg<u32>,
    index: u16,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, multiple of 8) over
    /// `buf` for hardware queue `index` (0..128). `regs` is a handle to
    /// BAR0; the queue only touches `TDT(index)`. Zeroes the descriptors.
    pub fn new(buf: D, regs: M, index: u16, count: u32, max_ring: u32) -> Result<Self> {
        check_geometry(index, count, max_ring)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            tdt: tdt(usize::from(index)),
            index,
        })
    }

    /// Rebuild a queue from its buffer and the [`state`](Self::state) it
    /// reported (in another context). `None` if the state is not one a
    /// ring of this size can be in; nothing is zeroed or written.
    pub fn from_parts(buf: D, regs: M, index: u16, count: u32, state: QueueState) -> Option<Self> {
        check_geometry(index, count, u32::MAX).ok()?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN).ok()?;
        ring.restore(state.head, state.rung, state.tail)
            .then_some(Self {
                ring,
                regs,
                tdt: tdt(usize::from(index)),
                index,
            })
    }

    /// The indices ([`from_parts`](Self::from_parts) takes them back).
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
    /// Bytes of descriptor memory (`TDLEN`).
    #[inline(always)]
    #[must_use]
    pub fn len_bytes(&self) -> u32 {
        self.ring.len_bytes() as u32
    }
    /// Bus address of descriptor 0 (`TDBAL`/`TDBAH`).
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
    /// `ixgbe_desc_unused()`.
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
    /// Has the tail moved since the last `TDT` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Data descriptors a frame needs (`TXD_USE_COUNT` over every
    /// segment).
    #[inline]
    #[must_use]
    pub fn data_descriptors_needed(&self, segments: impl Iterator<Item = Segment>) -> u32 {
        data_descriptors_needed(segments)
    }

    /// Write the descriptors for one frame without ringing the doorbell
    /// (Linux `ixgbe_xmit_frame_ring()` with `xmit_more`). `segments` is
    /// walked twice, hence `Clone`. Fails with [`TxError::RingFull`] if
    /// fewer than `count + 3` descriptors are free.
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let count = data_descriptors_needed(segments.clone());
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
        let vlan = flags.vlan.unwrap_or(0);
        let first = self.ring.tail();
        // ixgbe_tx_cmd_type(): DTYP_DATA | DEXT | IFCS, VLE, TSE, ^IFCS.
        let mut cmd = TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::IFCS, 1);
        if flags.vlan.is_some() {
            cmd = cmd.with(TxCmd::VLE, 1);
        }
        if flags.no_fcs {
            cmd = cmd.without(TxCmd::IFCS);
        }
        let mut popts = 0u8;
        let mut hdr_len = 0u32;
        // ixgbe_tso() / ixgbe_tx_csum(): the context descriptor. Without
        // an offload Linux writes one only to carry the VLAN tag.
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
        if let Some(c) = ctx {
            // "+ 1 desc for context descriptor" in the gap pays for it.
            let slot = self.ring.claim().unwrap_or(first);
            self.ring.write(slot, &c.encode());
        }
        // ixgbe_tx_map(): one descriptor per 16 KiB chunk of each segment;
        // the first carries olinfo_status (PAYLEN, POPTS), later ones zero
        // it ("tx_desc->read.olinfo_status = 0").
        let mut last = first;
        let mut first_data = true;
        for seg in segments {
            let mut off = 0u32;
            while off < seg.len {
                let size = (seg.len - off).min(MAX_DATA_PER_TXD);
                let slot = self.ring.claim().unwrap_or(first);
                let d = TxData {
                    addr: seg.addr.offset(u64::from(off)).0,
                    len: size as u16,
                    tstamp: flags.timestamp,
                    tstamp_reg: 0,
                    timer1: false,
                    cmd,
                    idx: 0,
                    popts: if first_data { popts } else { 0 },
                    paylen: if first_data { paylen } else { 0 },
                };
                self.ring.write(slot, &d.encode());
                last = slot;
                first_data = false;
                off += size;
            }
        }
        // "set the last descriptor's EOP and RS" (IXGBE_TXD_CMD)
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

    /// Publish the tail: fence, one 32-bit store to `TDT`.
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
        let done = buf.read_u32_le(off) & STAT_DD != 0;
        if done {
            hal.fence(Fence::DmaRead);
        }
        done
    }

    /// Reclaim `handle` if it is done: advance the head past its
    /// descriptors (`ixgbe_clean_tx_irq()`). Handles are reclaimed in
    /// transmit order; `handle.first` must be the head.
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

    /// `ixgbe_clean_tx_irq()`'s wake condition.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= WAKE_THRESHOLD
    }

    /// Back to empty after a reset (`ixgbe_clean_tx_ring()`).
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
    /// Hand back the descriptor memory and the register handle (after the
    /// queue is disabled).
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
    /// Is descriptor `slot` written back as done (tests)?
    pub fn desc_done(&self, slot: Slot) -> bool {
        let mut d = [0u8; DESC_SIZE];
        self.ring
            .buffer()
            .read_bytes(self.ring.offset(slot), &mut d);
        tx_desc_done(&d)
    }
}

/// `TXD_USE_COUNT` summed over the segments: `Σ ceil(len / 16 KiB)`.
#[inline]
#[must_use]
pub fn data_descriptors_needed(segments: impl Iterator<Item = Segment>) -> u32 {
    let mut n = 0u32;
    for s in segments {
        n = n.saturating_add(s.len.div_ceil(MAX_DATA_PER_TXD));
    }
    n
}

/// The queue index and descriptor count a ring may have
/// (`IXGBE_MIN_TXD..=IXGBE_MAX_TXD_*`, a multiple of 8).
pub(crate) fn check_geometry(index: u16, count: u32, max_ring: u32) -> Result<(), Invalid> {
    if usize::from(index) >= MAX_TX_QUEUES {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=max_ring).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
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

    type Q = TxQueue<ArrayMmio<0x2000>, HostDma<Vec<u8>>>;

    fn queue(count: u32) -> Q {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
            8192,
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
        let bad = |count, len, addr, idx| {
            Q::new(
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                ArrayMmio::new(),
                idx,
                count,
                8192,
            )
            .err()
            .unwrap()
        };
        assert!(matches!(
            bad(60, 4096, 0x1000, 0),
            Error::Invalid(Invalid::RingSize(60))
        ));
        assert!(matches!(
            bad(16384, 1 << 18, 0x1000, 0),
            Error::Invalid(Invalid::RingSize(16384))
        ));
        assert!(matches!(
            bad(64, 512, 0x1000, 0),
            Error::Invalid(Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            })
        ));
        assert!(matches!(
            bad(64, 1024, 0x1040, 0),
            Error::Invalid(Invalid::BufferMisaligned { align: 128 })
        ));
        assert!(matches!(
            bad(64, 1024, 0x1000, 128),
            Error::Invalid(Invalid::QueueIndex(128))
        ));
    }

    #[test]
    fn frames_follow_ixgbe_tx_map() {
        let hal = NopHal::new();
        let mut q = queue(64);
        let segs = [
            Segment::new(BusAddr(0x2000), 20_000),
            Segment::new(BusAddr(0x9000), 60),
        ];
        assert_eq!(q.data_descriptors_needed(segs.iter().copied()), 3);
        let h = q
            .transmit(&hal, segs.iter().copied(), TxFlags::default())
            .unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(2), 3));
        assert_eq!(q.mmio().word(tdt(0).offset), 3);
        let d0 = TxData::decode(&desc(&q, 0));
        assert_eq!((d0.addr, d0.len, d0.paylen), (0x2000, 16384, 20_060));
        let d1 = TxData::decode(&desc(&q, 1));
        assert_eq!((d1.addr, d1.len), (0x2000 + 16384, 20_000 - 16384));
        let d2 = TxData::decode(&desc(&q, 2));
        assert!(d2.cmd.is_set(TxCmd::EOP) && d2.cmd.is_set(TxCmd::RS));
        assert_eq!(tx_desc_kind(&desc(&q, 2)), TxDescKind::Data);
        assert!(!q.reclaim(&hal, &h));
        complete(&mut q, Slot(2));
        assert!(q.reclaim(&hal, &h));
        assert_eq!(q.in_flight(), 0);
    }

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn offloads_and_state_roundtrip() {
        let hal = NopHal::new();
        let mut q = queue(64);
        let tso = TxFlags {
            vlan: Some(7),
            offload: Offload::Tso(Tso {
                ipv4: true,
                l3_offset: 14,
                l4_offset: 34,
                hdr_len: 54,
                mss: 1448,
            }),
            ..TxFlags::default()
        };
        let segs = [
            Segment::new(BusAddr(0x4000), 54),
            Segment::new(BusAddr(0x5000), 9000),
        ];
        let h = q.transmit(&hal, segs.iter().copied(), tso).unwrap();
        assert_eq!(h.count, 3);
        let c = TxContext::decode(&desc(&q, 0));
        assert_eq!((c.l4len, c.mss, c.ipv4, c.vlan), (20, 1448, true, 7));
        let d = TxData::decode(&desc(&q, 1));
        assert_eq!((d.popts, d.paylen), (POPTS_TXSM | POPTS_IXSM, 9000));
        assert!(d.cmd.is_set(TxCmd::TSE) && d.cmd.is_set(TxCmd::VLE));
        let s = q.state();
        assert_eq!((s.head, s.rung, s.tail), (0, 3, 3));
        let (buf, regs) = q.into_buffers();
        let q2 = Q::from_parts(buf, regs, 0, 64, s).unwrap();
        assert_eq!(q2.state(), s);
        assert_eq!(q2.in_flight(), 3);
        assert!(matches!(
            queue(64).transmit(
                &hal,
                [Segment::new(BusAddr(0), 0)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
    }
}
