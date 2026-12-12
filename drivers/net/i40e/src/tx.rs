//! The transmit data path: a LAN descriptor ring over `DmaBuffer`, filled
//! from caller `(BusAddr, len)` segments and reclaimed through head
//! write-back (Linux `i40e_txrx.c`: `i40e_xmit_frame_ring()`,
//! `i40e_tx_map()`, `i40e_tso()`, `i40e_tx_enable_csum()`,
//! `i40e_create_tx_ctx()`, `i40e_maybe_stop_tx()`, `i40e_clean_tx_irq()`;
//! `i40e_txrx.h` `i40e_get_head()`).
//!
//! The queue context the controller writes enables head write-back
//! (`head_wb_ena`) to the four bytes after the last descriptor
//! (`i40e_configure_tx_ring()`: `head_wb_addr = dma + count *
//! sizeof(desc)`), so the ring's buffer is `count * 16 + 4` bytes and a
//! completion is one 32-bit load.
//!
//! Synchronous, `#[inline]`, never waits, never formats. The caller owns
//! frame buffers and keeps each [`TxHandle`] until reclaimed.
//!
//! ## Memory ordering
//!
//! [`TxQueue::ring_doorbell`] issues `Fence::DmaWrite` before the
//! `QTX_TAIL` store (`wmb()` in `i40e_tx_map()`); a reclaim that sees the
//! head move issues `Fence::DmaRead` before releasing descriptors
//! (`smp_rmb()` in `i40e_clean_tx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

pub use hw::Segment;

use crate::error::{Invalid, Result};
use crate::regs::qtx_tail;
use crate::wire::tx::{DESC_SHIFT, DESC_SIZE, TxContext, TxData, cmd, ctx_cmd, offset};

/// `I40E_MIN_NUM_DESCRIPTORS`.
pub const MIN_RING: u32 = 64;
/// `I40E_DEFAULT_NUM_DESCRIPTORS`.
pub const DEFAULT_RING: u32 = 512;
/// `I40E_REQ_DESCRIPTOR_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 32;
/// The queue context's `base` is in 128-byte units.
pub const RING_ALIGN: u64 = 128;
/// `I40E_MAX_DATA_PER_TXD`: 16 KiB - 1.
pub const MAX_DATA_PER_TXD: u32 = 16 * 1024 - 1;
/// `I40E_MAX_READ_REQ_SIZE`.
pub const MAX_READ_REQ_SIZE: u32 = 4096;
/// `I40E_MAX_DATA_PER_TXD_ALIGNED`: 12 KiB.
pub const MAX_DATA_PER_TXD_ALIGNED: u32 = MAX_DATA_PER_TXD & !(MAX_READ_REQ_SIZE - 1);
/// `DESC_NEEDED`: `MAX_SKB_FRAGS + 6`.
pub const DESC_NEEDED: u32 = 17 + 6;
/// The four bytes of head write-back after the ring.
pub const HEAD_WB_LEN: usize = 4;
/// The most PF queues a function may have (`QTX_TAIL` has 1536 rows).
pub const MAX_QUEUES: u16 = 1536;

/// The descriptor ring and head write-back bytes a ring of `count` needs.
#[inline]
#[must_use]
pub const fn ring_bytes(count: u32) -> usize {
    count as usize * DESC_SIZE + HEAD_WB_LEN
}

/// The L4 protocol of a checksum or TSO offload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L4 {
    /// TCP with a header of `hdr_len` bytes.
    Tcp {
        /// `tcp_hdrlen()`.
        hdr_len: u8,
    },
    /// UDP (8-byte header).
    Udp,
    /// SCTP (12-byte header).
    Sctp,
}

impl L4 {
    /// The header length the descriptor's `L4LEN` field carries.
    #[inline]
    #[must_use]
    pub const fn hdr_len(self) -> u32 {
        match self {
            L4::Tcp { hdr_len } => hdr_len as u32,
            L4::Udp => 8,
            L4::Sctp => 12,
        }
    }
}

/// Header geometry for checksum insertion (`i40e_tx_enable_csum()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Csum {
    /// IPv4 (else IPv6).
    pub ipv4: bool,
    /// MAC header length (`skb_network_offset`), even.
    pub mac_len: u8,
    /// IP header length, a multiple of 4.
    pub ip_len: u8,
    /// The transport.
    pub l4: L4,
}

/// Hardware offload for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None.
    #[default]
    None,
    /// Insert the L4 checksum.
    Checksum(Csum),
    /// TCP segmentation (`i40e_tso()`): the IPv4 checksum too.
    Tso {
        /// Header geometry; `l4` must be TCP.
        csum: Csum,
        /// `gso_size`.
        mss: u16,
    },
}

/// Per-frame options.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Insert this 802.1Q tag (`I40E_TX_FLAGS_HW_VLAN`, `IL2TAG1`).
    pub vlan: Option<u16>,
    /// Offload.
    pub offload: Offload,
}

/// What a transmit used, kept until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (the context descriptor if one was written).
    pub first: Slot,
    /// The `EOP` descriptor (`next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`i40e_maybe_stop_tx()`).
    RingFull {
        /// Descriptors the frame needs.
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

/// A queue's indices (`DescRing::restore`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// Oldest descriptor not released.
    pub head: u32,
    /// The tail last stored to the doorbell.
    pub rung: u32,
    /// Next descriptor to fill.
    pub tail: u32,
}

/// `i40e_tx_map()`'s split of one segment: the descriptor sizes, the
/// first chunk extended to the next 4 KiB boundary ("align size to end of
/// page"), then 12 KiB chunks while more than 16 KiB - 1 remains. Calls
/// `emit(offset, size)` per descriptor and returns how many.
#[inline]
pub fn split_segment(addr: u64, len: u32, mut emit: impl FnMut(u32, u32)) -> u32 {
    let mut size = len;
    let mut at = 0u32;
    let mut n = 0u32;
    let mut max_data =
        MAX_DATA_PER_TXD_ALIGNED + ((addr as u32).wrapping_neg() & (MAX_READ_REQ_SIZE - 1));
    while size > MAX_DATA_PER_TXD {
        emit(at, max_data);
        at += max_data;
        size -= max_data;
        n += 1;
        max_data = MAX_DATA_PER_TXD_ALIGNED;
    }
    emit(at, size);
    n + 1
}

/// Data descriptors a frame needs.
#[inline]
#[must_use]
pub fn data_descriptors_needed(segments: impl Iterator<Item = Segment>) -> u32 {
    let mut n = 0u32;
    for s in segments {
        n = n.saturating_add(split_segment(s.addr.0, s.len, |_, _| {}));
    }
    n
}

/// `(cmd, offset)` for a checksum offload (`i40e_tx_enable_csum()`);
/// `tso` adds IPv4 header checksum insertion.
#[inline]
#[must_use]
pub const fn csum_fields(c: Csum, tso: bool) -> (u16, u32) {
    let mut cmd = if c.ipv4 {
        if tso {
            cmd::IIPT_IPV4_CSUM
        } else {
            cmd::IIPT_IPV4
        }
    } else {
        cmd::IIPT_IPV6
    };
    cmd |= match c.l4 {
        L4::Tcp { .. } => cmd::L4T_EOFT_TCP,
        L4::Udp => cmd::L4T_EOFT_UDP,
        L4::Sctp => cmd::L4T_EOFT_SCTP,
    };
    (
        cmd,
        offset(c.mac_len as u32, c.ip_len as u32, c.l4.hdr_len()),
    )
}

/// A transmit queue: a [`DescRing`] of 16-byte descriptors, its head
/// write-back word, and `QTX_TAIL(index)`.
pub struct TxQueue<M, D> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    tail: Reg<u32>,
    index: u16,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, multiple of 32)
    /// over `buf` ([`ring_bytes`]`(count)`, 128-byte aligned) for PF
    /// queue `index`. Zeroes the descriptors and the write-back word.
    pub fn new(buf: D, regs: M, index: u16, count: u32, max_ring: u32) -> Result<Self> {
        check_geometry(index, count, max_ring)?;
        check_len(&buf, count)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        let wb = count as usize * DESC_SIZE;
        ring.buffer_mut().zero(wb, HEAD_WB_LEN);
        ring.buffer().sync_for_device(wb, HEAD_WB_LEN);
        Ok(Self {
            ring,
            regs,
            tail: qtx_tail(usize::from(index)),
            index,
        })
    }

    /// Rebuild from a buffer and a reported [`state`](Self::state).
    pub fn from_parts(buf: D, regs: M, index: u16, count: u32, state: QueueState) -> Option<Self> {
        check_geometry(index, count, u32::MAX).ok()?;
        check_len(&buf, count).ok()?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN).ok()?;
        ring.restore(state.head, state.rung, state.tail)
            .then_some(Self {
                ring,
                regs,
                tail: qtx_tail(usize::from(index)),
                index,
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
    /// Bus address of descriptor 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Bus address of the head write-back word.
    #[inline]
    #[must_use]
    pub fn head_wb_addr(&self) -> BusAddr {
        self.ring
            .bus_addr()
            .offset((self.count() as usize * DESC_SIZE) as u64)
    }
    /// Free descriptors (`I40E_DESC_UNUSED`).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Descriptors handed to the device and not reclaimed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// Next descriptor to fill.
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Oldest descriptor not reclaimed.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }

    /// Write one frame's descriptors without ringing the doorbell
    /// (`i40e_xmit_frame_ring()` with `xmit_more`): a context descriptor
    /// for TSO, then the data descriptors, `ICRC` on all, `EOP|RS` on the
    /// last. `segments` is walked twice.
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let data = data_descriptors_needed(segments.clone());
        let ctx = matches!(flags.offload, Offload::Tso { .. });
        let need = data + u32::from(ctx);
        let free = self.ring.free();
        // i40e_xmit_frame_ring(): "count + 4 + 1" -- the context
        // descriptor and a gap so the tail never touches the head.
        if free < need + 4 {
            return Err(TxError::RingFull {
                need: need + 4,
                free,
            });
        }
        let total: u64 = segments.clone().map(|s| u64::from(s.len)).sum();
        if total == 0 {
            return Err(Invalid::EmptyFrame.into());
        }
        let mut td_cmd = cmd::ICRC;
        let mut td_offset = 0u32;
        let mut tag = 0u16;
        if let Some(v) = flags.vlan {
            td_cmd |= cmd::IL2TAG1;
            tag = v;
        }
        let mut cd = None;
        match flags.offload {
            Offload::None => {}
            Offload::Checksum(c) => {
                let (c, o) = csum_fields(c, false);
                td_cmd |= c;
                td_offset = o;
            }
            Offload::Tso { csum, mss } => {
                let (c, o) = csum_fields(csum, true);
                td_cmd |= c;
                td_offset = o;
                let hdr =
                    u64::from(csum.mac_len) + u64::from(csum.ip_len) + u64::from(csum.l4.hdr_len());
                let paylen = total.checked_sub(hdr).filter(|p| *p <= 0x3_FFFF).ok_or(
                    Invalid::PayloadTooLong(u32::try_from(total).unwrap_or(u32::MAX)),
                )?;
                cd = Some(TxContext {
                    cmd: ctx_cmd::TSO,
                    tso_len: paylen as u32,
                    mss,
                    ..TxContext::default()
                });
            }
        }
        let first = self.ring.tail();
        if let Some(c) = cd {
            let slot = self.ring.claim().unwrap_or(first);
            self.ring.write(slot, &c.encode());
        }
        let mut last = first;
        let mut left = data;
        for seg in segments {
            let base = seg.addr.0;
            split_segment(base, seg.len, |at, size| {
                left -= 1;
                let mut c = td_cmd;
                if left == 0 {
                    c |= cmd::EOP | cmd::RS;
                }
                let d = TxData {
                    addr: base + u64::from(at),
                    cmd: c,
                    offset: td_offset,
                    size: size as u16,
                    l2tag1: tag,
                };
                let slot = self.ring.claim().unwrap_or(first);
                self.ring.write(slot, &d.encode());
                last = slot;
            });
        }
        Ok(TxHandle {
            first,
            last,
            count: need,
        })
    }

    /// Publish the tail: fence, one 32-bit store to `QTX_TAIL`.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        self.ring.ring_doorbell(hal, &self.regs, self.tail);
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

    /// The device's head (`i40e_get_head()`): one 32-bit load of the
    /// write-back word.
    #[inline]
    #[must_use]
    pub fn hw_head(&self) -> u32 {
        let off = self.count() as usize * DESC_SIZE;
        let buf = self.ring.buffer();
        buf.sync_for_cpu(off, HEAD_WB_LEN);
        buf.read_u32_le(off)
    }

    /// Has the device consumed `handle` (the head moved past its last
    /// descriptor)? A `Fence::DmaRead` follows a yes.
    #[inline]
    #[must_use]
    pub fn is_done<B: Barrier + ?Sized>(&self, hal: &B, handle: &TxHandle) -> bool {
        let hw = self.hw_head();
        let r = self.ring.ring();
        if hw >= r.size() {
            return false;
        }
        let done = r.distance(r.head().0, hw) > r.distance(r.head().0, handle.last.0);
        if done {
            hal.fence(Fence::DmaRead);
        }
        done
    }

    /// Reclaim `handle` if done (`i40e_clean_tx_irq()`); handles are
    /// reclaimed in order, `handle.first` must be the head.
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

    /// Release every descriptor the device has consumed; returns how
    /// many (frames are the caller's to count by their handles).
    #[inline]
    pub fn reclaim_all<B: Barrier + ?Sized>(&mut self, hal: &B) -> u32 {
        let hw = self.hw_head();
        if hw >= self.count() || hw == self.ring.head().0 {
            return 0;
        }
        hal.fence(Fence::DmaRead);
        let n = self.ring.ring().distance(self.ring.head().0, hw);
        let n = n.min(self.ring.len());
        for _ in 0..n {
            let _ = self.ring.pop();
        }
        n
    }

    /// `i40e_clean_tx_irq()`'s wake condition (`TX_WAKE_THRESHOLD`).
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= DESC_NEEDED * 2
    }

    /// Back to empty after the queue is disabled (`i40e_clean_tx_ring()`).
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
        let wb = self.count() as usize * DESC_SIZE;
        self.ring.buffer_mut().zero(wb, HEAD_WB_LEN);
        self.ring.buffer().sync_for_device(wb, HEAD_WB_LEN);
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

pub(crate) fn check_geometry(index: u16, count: u32, max_ring: u32) -> Result<(), Invalid> {
    if index >= MAX_QUEUES {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=max_ring).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
        return Err(Invalid::RingSize(count));
    }
    Ok(())
}

fn check_len<D: DmaBuffer>(buf: &D, count: u32) -> Result<(), Invalid> {
    let need = ring_bytes(count);
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use crate::testutil::{Bar, big};
    use hw::NopHal;
    use hw::dma::HostDma;
    use proptest::prelude::*;
    use std::boxed::Box;
    use std::vec;
    use std::vec::Vec;

    type Q<'a> = TxQueue<&'a Bar, HostDma<Vec<u8>>>;

    fn queue(regs: &Bar, count: u32) -> Q<'_> {
        TxQueue::new(
            HostDma::new(vec![0u8; ring_bytes(count)], BusAddr(0x10_0000)),
            regs,
            0,
            count,
            4096,
        )
        .unwrap()
    }

    fn desc(q: &Q<'_>, i: u32) -> [u8; 16] {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(i as usize * 16, &mut d);
        d
    }

    #[test]
    fn rejects_bad_rings() {
        big(|| {
            let regs = Box::new(Bar::new());
            let bad = |count, len, addr| {
                TxQueue::new(
                    HostDma::new(vec![0u8; len], BusAddr(addr)),
                    &*regs,
                    0,
                    count,
                    4096,
                )
                .err()
                .unwrap()
            };
            assert!(matches!(
                bad(48, 4096, 0x1000),
                Error::Invalid(Invalid::RingSize(48))
            ));
            assert!(matches!(
                bad(80, 4096, 0x1000),
                Error::Invalid(Invalid::RingSize(80))
            ));
            assert!(matches!(
                bad(64, 1024, 0x1000),
                Error::Invalid(Invalid::BufferTooSmall { need: 1028, .. })
            ));
            assert!(matches!(
                bad(64, 2048, 0x1040),
                Error::Invalid(Invalid::BufferMisaligned { align: 128 })
            ));
        });
    }

    #[test]
    fn segments_split_like_i40e_tx_map() {
        let mut sizes = Vec::new();
        // 40000 bytes at an address 0x800 into a page: the first chunk
        // runs to a 4 KiB boundary past 12 KiB.
        let n = split_segment(0x1800, 40_000, |_, s| sizes.push(s));
        assert_eq!(sizes, [12288 + 2048, 12288, 40_000 - 14336 - 12288]);
        assert_eq!(n, 3);
        assert_eq!(split_segment(0, 16383, |_, _| {}), 1);
        assert_eq!(split_segment(0, 16384, |_, _| {}), 2);
    }

    #[test]
    fn a_frame_and_its_head_write_back() {
        big(|| {
            let hal = NopHal::new();
            let regs = Box::new(Bar::new());
            let mut q = queue(&regs, 64);
            let segs = [
                Segment::new(BusAddr(0x2000), 1000),
                Segment::new(BusAddr(0x9000), 60),
            ];
            let flags = TxFlags {
                vlan: Some(5),
                ..TxFlags::default()
            };
            let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
            assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(1), 2));
            let d0 = TxData::decode(&desc(&q, 0)).unwrap();
            assert_eq!((d0.addr, d0.size, d0.l2tag1), (0x2000, 1000, 5));
            assert_eq!(d0.cmd, cmd::ICRC | cmd::IL2TAG1);
            let d1 = TxData::decode(&desc(&q, 1)).unwrap();
            assert_eq!(d1.cmd, cmd::ICRC | cmd::IL2TAG1 | cmd::EOP | cmd::RS);
            assert_eq!(regs.word(qtx_tail(0).offset), 2);
            assert!(!q.reclaim(&hal, &h));
            q.buffer_mut().write_u32_le(64 * 16, 2);
            assert!(q.reclaim(&hal, &h));
            assert_eq!(q.in_flight(), 0);
        });
    }

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn tso_writes_a_context_descriptor() {
        big(|| {
            let hal = NopHal::new();
            let regs = Box::new(Bar::new());
            let mut q = queue(&regs, 64);
            let csum = Csum {
                ipv4: true,
                mac_len: 14,
                ip_len: 20,
                l4: L4::Tcp { hdr_len: 20 },
            };
            let segs = [
                Segment::new(BusAddr(0x4000), 54),
                Segment::new(BusAddr(0x5000), 9000),
            ];
            let flags = TxFlags {
                vlan: None,
                offload: Offload::Tso { csum, mss: 1448 },
            };
            let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
            assert_eq!(h.count, 3);
            let c = TxContext::decode(&desc(&q, 0)).unwrap();
            assert_eq!((c.cmd, c.tso_len, c.mss), (ctx_cmd::TSO, 9000, 1448));
            let d = TxData::decode(&desc(&q, 1)).unwrap();
            assert_eq!(d.cmd & cmd::IIPT_IPV4_CSUM, cmd::IIPT_IPV4_CSUM);
            assert_eq!(d.offset, offset(14, 20, 20));
            let s = q.state();
            let (buf, r) = q.into_buffers();
            let q2 = TxQueue::from_parts(buf, r, 0, 64, s).unwrap();
            assert_eq!(q2.in_flight(), 3);
        });
    }

    proptest! {
        #[test]
        fn split_covers_the_segment(addr in any::<u32>(), len in 1u32..200_000) {
            let (mut sum, mut next, mut count) = (0u32, 0u32, 0u32);
            let n = split_segment(u64::from(addr), len, |at, s| {
                assert_eq!(at, next);
                assert!((1..=MAX_DATA_PER_TXD).contains(&s));
                next += s;
                sum += s;
                count += 1;
            });
            prop_assert_eq!(sum, len);
            prop_assert_eq!(n, count);
        }
    }
}
