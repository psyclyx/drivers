//! The transmit data path: a descriptor ring over `DmaBuffer`, filled from
//! caller-provided `(BusAddr, len)` segments with advanced data (and
//! context) descriptors and reclaimed on `DD` (Linux `igc_main.c`:
//! `igc_xmit_frame()`, `igc_xmit_frame_ring()`, `igc_tso()`,
//! `igc_tx_csum()`, `igc_tx_ctxtdesc()`, `igc_tx_cmd_type()`,
//! `igc_tx_olinfo_status()`, `igc_tx_map()`, `igc_maybe_stop_tx()`,
//! `igc_clean_tx_irq()`).
//!
//! Synchronous, `#[inline]`, never waits, never formats. The caller owns
//! the frame buffers and keeps each [`TxHandle`] until
//! [`TxQueue::reclaim`] says the hardware is done; the driver never touches
//! payload. Same shape as `igb::tx`; the differences are igc's: the
//! five-descriptor reserve (`count + 5`: two for the head/tail gap, one for
//! the context descriptor, two for a launch-time empty frame), the 17-byte
//! minimum frame (`TCTL.PSP`), the timestamp register select, and no
//! per-ring context index.
//!
//! ## Memory ordering
//!
//! [`TxQueue::ring_doorbell`] issues [`Fence::DmaWrite`](hw::Fence)
//! before the `TDT` store (`wmb()` in `igc_tx_map()`); [`TxQueue::reclaim`]
//! issues [`Fence::DmaRead`](hw::Fence) after seeing `DD` (`smp_rmb()`
//! in `igc_clean_tx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Error, Invalid};
use crate::regs::{MAX_QUEUES, tdt};
use crate::wire::tx::{
    L4Type, MAX_PAYLEN, POPTS_IXSM, POPTS_TXSM, STAT_DD, STATUS_OFFSET, TxCmd, TxContext, TxData,
    tx_desc_done,
};
use crate::wire::{DESC_SHIFT, DESC_SIZE};

/// `IGC_MIN_TXD`.
pub const MIN_RING: u32 = 64;
/// `IGC_MAX_TXD`.
pub const MAX_RING: u32 = 4096;
/// `IGC_DEFAULT_TXD`.
pub const DEFAULT_RING: u32 = 256;
/// `REQ_TX_DESCRIPTOR_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 8;
/// Descriptor rings must be 128-byte aligned (`TDBAL` ignores bits 6:0).
pub const RING_ALIGN: u64 = 128;
/// `IGC_MAX_DATA_PER_TXD`: 32 KiB per data descriptor.
pub const MAX_DATA_PER_TXD: u32 = 1 << 15;
/// `DESC_NEEDED`: `MAX_SKB_FRAGS + 4`.
pub const DESC_NEEDED: u32 = 21;
/// `TX_WAKE_THRESHOLD`: `DESC_NEEDED * 2`.
pub const WAKE_THRESHOLD: u32 = DESC_NEEDED * 2;
/// `igc_xmit_frame_ring()`'s reserve: "+ 2 desc gap to keep tail from
/// touching head, + 1 desc for context descriptor, + 2 desc for inserting
/// an empty packet for launch time".
pub const GAP: u32 = 5;
/// `igc_xmit_frame()`: "The minimum packet size with TCTL.PSP set is 17".
/// Linux pads; the driver never touches payload, so it refuses.
pub const MIN_FRAME: u32 = 17;

pub use hw::Segment;

/// Hardware offload for one frame (`IGC_TX_FLAGS_CSUM` / `_TSO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None.
    #[default]
    None,
    /// Insert one L4 checksum (`igc_tx_csum()`).
    Checksum {
        /// Network header offset (`skb_network_offset`).
        l3_offset: u8,
        /// Transport header offset (`skb_checksum_start_offset`).
        l4_offset: u8,
        /// The transport protocol (from `skb->csum_offset`).
        l4: L4Type,
    },
    /// TCP segmentation (`igc_tso()`).
    Tso(Tso),
}

/// TSO parameters as `igc_tso()` derives them from the headers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tso {
    /// IPv4 (insert the IP checksum too) or IPv6.
    pub ipv4: bool,
    /// Network header offset.
    pub l3_offset: u8,
    /// Transport header offset.
    pub l4_offset: u8,
    /// Total header length: `l4_offset + tcp header`.
    pub hdr_len: u8,
    /// Segment size (`gso_size`).
    pub mss: u16,
}

/// A hardware transmit timestamp request (`IGC_TX_FLAGS_TSTAMP*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TstampRequest {
    /// Which of the four `TXSTMP` register pairs latches it
    /// (`igc_request_tx_tstamp()` hands out a free one).
    pub reg: u8,
    /// Use timer 1 (`IGC_TX_FLAGS_TSTAMP_TIMER_1`, `SOF_TIMESTAMPING_BIND_PHC`).
    pub timer1: bool,
}

/// Per-frame options (Linux `tx_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Insert this 802.1Q tag (`IGC_TX_FLAGS_VLAN`).
    pub vlan: Option<u16>,
    /// Do not append the FCS (`skb->no_fcs`).
    pub no_fcs: bool,
    /// Request a hardware timestamp.
    pub timestamp: Option<TstampRequest>,
    /// Offload.
    pub offload: Offload,
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (a context descriptor if one was written).
    pub first: Slot,
    /// Last descriptor: `EOP | RS`, whose `DD` means the frame is done
    /// (`next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Fewer than `count + 5` descriptors free (`NETDEV_TX_BUSY`): reclaim
    /// and retry.
    RingFull {
        /// Data descriptors the frame needs plus the reserve.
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

impl From<TxError> for Error {
    fn from(e: TxError) -> Self {
        match e {
            TxError::RingFull { need, free } => Invalid::TxRingFull { need, free }.into(),
            TxError::Invalid(i) => i.into(),
        }
    }
}

/// A transmit ring and its tail register: a [`DescRing`] of 16-byte
/// descriptors whose doorbell is `TDT(index)`.
pub struct TxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    tdt: Reg<u32>,
    index: u8,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// A ring of `count` descriptors (64..=4096, a multiple of 8) over
    /// `buf` for hardware queue `index` (0..4). `regs` is a handle to BAR0
    /// used only for `TDT(index)`. The descriptors are zeroed when
    /// [`configure_tx_ring`](crate::ctrl::Controller::configure_tx_ring) hands
    /// the ring to the device, behind its `DmaWrite` fence (zeroing here
    /// would be a DMA write no fence orders before the next register write).
    pub fn new(buf: D, regs: M, index: u8, count: u32) -> Result<Self, Error> {
        check_geometry(index, count)?;
        let ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        Ok(Self {
            ring,
            regs,
            tdt: tdt(usize::from(index)),
            index,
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
    /// `igc_desc_unused()`.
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

    /// Write the descriptors for one frame without ringing the doorbell
    /// (`igc_xmit_frame_ring()` with `xmit_more`). `segments` is walked
    /// twice (count, then fill), hence `Clone`.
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
        let first = self.ring.tail();
        let vlan = flags.vlan.unwrap_or(0);
        // igc_tx_cmd_type()
        let mut cmd = TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::IFCS, 1);
        if flags.vlan.is_some() {
            cmd = cmd.with(TxCmd::VLE, 1);
        }
        if flags.no_fcs {
            cmd = cmd.without(TxCmd::IFCS);
        }
        // igc_tso() / igc_tx_csum()
        let mut popts = 0u8;
        let mut hdr_len = 0u32;
        let ctx = match flags.offload {
            Offload::None => flags.vlan.map(TxContext::vlan_only),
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
        let total32 = u32::try_from(total).unwrap_or(u32::MAX);
        if total32 < MIN_FRAME {
            return Err(Invalid::ShortFrame(total32).into());
        }
        let paylen = total32
            .checked_sub(hdr_len)
            .filter(|p| *p <= MAX_PAYLEN)
            .ok_or(Invalid::PayloadTooLong(total32))?;
        if let Some(c) = ctx {
            let slot = self.ring.claim().unwrap_or(first);
            self.ring.write(slot, &c.encode());
        }
        let (tstamp, tstamp_reg, timer1) = match flags.timestamp {
            Some(t) => (true, t.reg & 3, t.timer1),
            None => (false, 0, false),
        };
        // igc_tx_map(): one descriptor per 32 KiB chunk of each segment;
        // the first carries olinfo_status, the rest zero it.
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
                    tstamp,
                    tstamp_reg,
                    timer1: timer1 && first_data,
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
        // "write last descriptor with RS and EOP bits" (IGC_TXD_DCMD)
        let off = self.ring.offset(last) + 11;
        let byte =
            self.ring.buffer().read_u8(off) | TxCmd(0).with(TxCmd::EOP, 1).with(TxCmd::RS, 1).0;
        self.ring.buffer_mut().write_u8(off, byte);
        self.ring.buffer().sync_for_device(off, 1);
        let used = self
            .ring
            .tail()
            .0
            .wrapping_sub(first.0)
            .wrapping_add(self.ring.size())
            % self.ring.size();
        Ok(TxHandle {
            first,
            last,
            count: used,
        })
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

    /// Has the hardware finished `handle` (`DD` on its last descriptor)?
    /// One load and a compare, then a `DmaRead` fence if set.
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

    /// Reclaim `handle` if it is done (`igc_clean_tx_irq()`). Handles go
    /// back in transmit order: `handle.first` must be the head.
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

    /// `igc_clean_tx_irq()`'s wake condition.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= WAKE_THRESHOLD
    }

    /// The watchdog's "We've lost link ... queued Tx work that's never
    /// going to get done" test: `igc_desc_unused() + 1 < count`.
    #[inline(always)]
    #[must_use]
    pub const fn has_pending_work(&self) -> bool {
        self.ring.free() + 1 < self.ring.size()
    }

    /// Back to empty (`igc_clean_tx_ring()`).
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
    /// Is descriptor `slot` written back as done (tests)?
    pub fn desc_done(&self, slot: Slot) -> bool {
        let mut d = [0u8; DESC_SIZE];
        self.ring
            .buffer()
            .read_bytes(self.ring.offset(slot), &mut d);
        tx_desc_done(&d)
    }
}

/// `TXD_USE_COUNT` summed over the segments: `Σ ceil(len / 32 KiB)`.
#[inline]
#[must_use]
pub fn data_descriptors_needed(segments: impl Iterator<Item = Segment>) -> u32 {
    let mut n = 0u32;
    for s in segments {
        n = n.saturating_add(s.len.div_ceil(MAX_DATA_PER_TXD));
    }
    n
}

/// The queue index and descriptor count a ring may have.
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
    use crate::wire::tx::{TxDescKind, tx_desc_kind, tx_desc_set_done};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    fn queue(count: u32) -> TxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>> {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            0,
            count,
        )
        .unwrap()
    }

    fn desc(q: &TxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>>, i: u32) -> [u8; 16] {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(i as usize * 16, &mut d);
        d
    }

    fn complete(q: &mut TxQueue<ArrayMmio<0x4000>, HostDma<Vec<u8>>>, slot: Slot) {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(slot.offset(16), &mut d);
        tx_desc_set_done(&mut d);
        q.buffer_mut().write_bytes(slot.offset(16), &d);
    }

    #[test]
    fn rejects_bad_rings() {
        let bad = |count, len, addr, idx| {
            TxQueue::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new(
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                ArrayMmio::new(),
                idx,
                count,
            )
            .err()
            .unwrap()
        };
        assert_eq!(
            bad(60, 4096, 0x1000, 0),
            Error::Invalid(Invalid::RingSize(60))
        );
        assert_eq!(
            bad(64, 512, 0x1000, 0),
            Error::Invalid(Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            })
        );
        assert_eq!(
            bad(64, 1024, 0x1040, 0),
            Error::Invalid(Invalid::BufferMisaligned { align: 128 })
        );
        assert_eq!(
            bad(64, 1024, 0x1000, 4),
            Error::Invalid(Invalid::QueueIndex(4))
        );
    }

    #[test]
    fn plain_frame_fills_like_igc_tx_map() {
        let hal = NopHal::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new();
        let mut q = queue(64);
        let segs = [
            Segment::new(BusAddr(0x2000), 40000),
            Segment::new(BusAddr(0x3_0000), 60),
        ];
        assert_eq!(data_descriptors_needed(segs.iter().copied()), 3);
        let h = q
            .transmit(&hal, segs.iter().copied(), TxFlags::default())
            .unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(2), 3));
        assert_eq!(q.mmio().word(tdt(0).offset), 3);
        let d0 = TxData::decode(&desc(&q, 0));
        assert_eq!(
            (d0.addr, d0.len, d0.paylen),
            (0x2000, 32768u32 as u16, 40060)
        );
        assert!(!d0.cmd.is_set(TxCmd::EOP) && d0.cmd.is_set(TxCmd::IFCS));
        let d1 = TxData::decode(&desc(&q, 1));
        assert_eq!((d1.addr, d1.len, d1.paylen), (0xA000, 7232, 0));
        let d2 = TxData::decode(&desc(&q, 2));
        assert!(d2.cmd.is_set(TxCmd::EOP) && d2.cmd.is_set(TxCmd::RS));
        assert!(q.has_pending_work());
        assert!(!q.reclaim(&hal, &h));
        complete(&mut q, Slot(2));
        assert!(q.desc_done(Slot(2)));
        assert!(q.reclaim(&hal, &h));
        assert_eq!((q.head(), q.in_flight()), (Slot(3), 0));
        assert!(!q.has_pending_work());
    }

    #[test]
    fn offloads_and_timestamps() {
        let hal = NopHal::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new();
        let mut q = queue(64);
        let segs = [Segment::new(BusAddr(0x2000), 1000)];
        let flags = TxFlags {
            vlan: Some(0x123),
            timestamp: Some(TstampRequest {
                reg: 2,
                timer1: true,
            }),
            offload: Offload::Checksum {
                l3_offset: 14,
                l4_offset: 34,
                l4: L4Type::Udp,
            },
            ..TxFlags::default()
        };
        let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
        assert_eq!(h.count, 2);
        assert_eq!(tx_desc_kind(&desc(&q, 0)), TxDescKind::Context);
        let c = TxContext::decode(&desc(&q, 0));
        assert_eq!((c.maclen, c.iplen, c.vlan, c.idx), (14, 20, 0x123, 0));
        let d = TxData::decode(&desc(&q, 1));
        assert_eq!(
            (d.popts, d.tstamp, d.tstamp_reg, d.timer1),
            (POPTS_TXSM, true, 2, true)
        );
        assert!(d.cmd.is_set(TxCmd::VLE));
        let tso = TxFlags {
            offload: Offload::Tso(Tso {
                ipv4: false,
                l3_offset: 14,
                l4_offset: 54,
                hdr_len: 74,
                mss: 1428,
            }),
            ..TxFlags::default()
        };
        let segs = [
            Segment::new(BusAddr(0x4000), 74),
            Segment::new(BusAddr(0x5000), 9000),
        ];
        let h = q.transmit(&hal, segs.iter().copied(), tso).unwrap();
        let d = TxData::decode(&desc(&q, h.first.0 + 1));
        assert_eq!((d.popts, d.paylen), (POPTS_TXSM, 9000));
        assert!(d.cmd.is_set(TxCmd::TSE));
        assert!(!TxContext::decode(&desc(&q, h.first.0)).ipv4);
    }

    #[test]
    fn reserve_short_frames_and_errors() {
        let hal = NopHal::<ArrayMmio<0x4000>, HostDma<Vec<u8>>>::new();
        let mut q = queue(64);
        let seg = [Segment::new(BusAddr(0x2000), 60)];
        let mut handles = Vec::new();
        loop {
            match q.transmit(&hal, seg.iter().copied(), TxFlags::default()) {
                Ok(h) => handles.push(h),
                Err(TxError::RingFull { need, free }) => {
                    assert_eq!(need, 6);
                    assert!(free < 6);
                    break;
                }
                Err(e) => panic!("{e:?}"),
            }
        }
        assert_eq!(handles.len(), 58);
        complete(&mut q, handles[0].last);
        assert!(q.reclaim(&hal, &handles[0]));
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 0)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
        q.reset();
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 16)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::ShortFrame(16)))
        ));
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 1 << 18)].iter().copied(),
                TxFlags::default()
            ),
            Err(TxError::Invalid(Invalid::PayloadTooLong(_)))
        ));
        let h = q
            .transmit(
                &hal,
                seg.iter().copied(),
                TxFlags {
                    no_fcs: true,
                    ..TxFlags::default()
                },
            )
            .unwrap();
        assert!(!TxData::decode(&desc(&q, h.last.0)).cmd.is_set(TxCmd::IFCS));
    }
}
