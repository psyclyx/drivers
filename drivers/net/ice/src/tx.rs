//! The transmit data path: a descriptor ring over `DmaBuffer` whose
//! doorbell is `QTX_COMM_DBELL(q)` (Linux `ice_txrx.c`:
//! `ice_xmit_frame_ring()`, `ice_tx_csum()`, `ice_tso()`, `ice_tx_map()`,
//! `ice_maybe_stop_tx()`, `ice_clean_tx_irq()`).
//!
//! Synchronous, `#[inline]`, never waits or formats. The caller owns the
//! frame buffers and keeps each [`TxHandle`] until [`TxQueue::reclaim`]
//! says the hardware wrote `DTYPE = 0xF` back over the frame's last
//! descriptor. The queue itself is created in firmware by the controller
//! ([`Controller::start_tx_queue`](crate::ctrl::Controller::start_tx_queue)),
//! which records its scheduler node here.
//!
//! ## Memory ordering
//!
//! [`TxQueue::ring_doorbell`] issues `Fence::DmaWrite` before the
//! doorbell store (`wmb()` in `ice_tx_map()`); [`TxQueue::is_done`]
//! issues `Fence::DmaRead` after seeing the done type (`smp_rmb()` in
//! `ice_clean_tx_irq()`).

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Reg, Slot};

use crate::error::{Invalid, Result};
use crate::regs::{MAX_TX_QUEUES, qtx_comm_dbell};
use crate::wire::desc::{
    CTX_MIN_MSS, DTYPE_DESC_DONE, IIPT_IPV4, IIPT_IPV4_CSUM, IIPT_IPV6, L4T_SCTP, L4T_TCP, L4T_UDP,
    LAST_DESC_CMD, MAX_TSO_LEN, TX_DESC_SHIFT, TX_DESC_SIZE, Tso, TxCmd, TxCtx, TxData, TxOffsets,
    chunks, first_chunk,
};

pub use hw::Segment;

/// `ICE_MIN_NUM_DESC`.
pub const MIN_RING: u32 = 64;
/// `ICE_REQ_DESC_MULTIPLE`.
pub const RING_MULTIPLE: u32 = 32;
/// `ICE_DFLT_NUM_TX_DESC`.
pub const DEFAULT_TX_RING: u32 = 256;
/// Ring bases are given to hardware in 128-byte units.
pub const RING_ALIGN: u64 = 128;
/// `ICE_DESCS_PER_CACHE_LINE + ICE_DESCS_FOR_CTX_DESC`: the slack
/// `ice_xmit_frame_ring()` keeps beyond a frame's data descriptors.
pub const GAP: u32 = 4 + 1;
/// `DESC_NEEDED`: `MAX_SKB_FRAGS + ICE_DESCS_FOR_CTX_DESC +
/// ICE_DESCS_PER_CACHE_LINE + ICE_DESCS_FOR_SKB_DATA_PTR` (17 + 1 + 4 + 1).
pub const DESC_NEEDED: u32 = 23;
/// `ICE_TX_WAKE_THRESHOLD` (`DESC_NEEDED * 2`).
pub const WAKE_THRESHOLD: u32 = DESC_NEEDED * 2;

/// The L4 protocol of a checksummed frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L4 {
    /// TCP.
    Tcp,
    /// UDP.
    Udp,
    /// SCTP.
    Sctp,
}

/// Header geometry of a frame the hardware checksums or segments.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Headers {
    /// MAC header bytes (`skb_network_offset`).
    pub l2: u16,
    /// IP header bytes.
    pub l3: u16,
    /// L4 header bytes.
    pub l4_len: u16,
    /// IPv4 (else IPv6).
    pub ipv4: bool,
    /// The L4 protocol.
    pub l4: L4,
}

/// Hardware offload for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Offload {
    /// None.
    #[default]
    None,
    /// Insert the L4 checksum (`ice_tx_csum()`).
    Checksum(Headers),
    /// TCP segmentation (`ice_tso()`): the IPv4 checksum is inserted too.
    Tso {
        /// The headers (TCP).
        headers: Headers,
        /// Segment size (`gso_size`, at least 64).
        mss: u16,
    },
}

/// Per-frame options (`tx_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Insert this 802.1Q tag (`ICE_TX_FLAGS_HW_VLAN`, `IL2TAG1`).
    pub vlan: Option<u16>,
    /// Offload.
    pub offload: Offload,
}

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (the context descriptor for TSO).
    pub first: Slot,
    /// The descriptor with `EOP | RS` (`next_to_watch`).
    pub last: Slot,
    /// Descriptors used.
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`ice_maybe_stop_tx()`): reclaim and retry.
    RingFull {
        /// Descriptors the frame needs plus the slack.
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

/// A queue's indices, to move it between contexts as its buffer plus this.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// Oldest descriptor not released.
    pub head: u32,
    /// The tail last stored to the doorbell.
    pub rung: u32,
    /// Next descriptor to fill.
    pub tail: u32,
}

/// Where firmware put a Tx queue in the scheduler (Add Tx LAN Queues'
/// answer), needed to disable it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxNode {
    /// The queue-group node it hangs under.
    pub parent: u32,
    /// Its own TEID.
    pub teid: u32,
}

/// A transmit ring and its doorbell.
pub struct TxQueue<M, D> {
    ring: DescRing<D, ConstShift<TX_DESC_SHIFT>>,
    regs: M,
    tail: Reg<u32>,
    index: u16,
    node: Option<TxNode>,
    vlan_l2tag2: bool,
}

/// Check a ring's length and the absolute queue index.
pub(crate) fn check_geometry(
    index: u16,
    max_index: usize,
    count: u32,
    max_ring: u32,
) -> Result<(), Invalid> {
    if usize::from(index) >= max_index {
        return Err(Invalid::QueueIndex(index));
    }
    if !(MIN_RING..=max_ring).contains(&count) || !count.is_multiple_of(RING_MULTIPLE) {
        return Err(Invalid::RingSize(count));
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// A ring of `count` descriptors (64..=`max_ring`, a multiple of 32)
    /// over `buf` for absolute Tx queue `index`; `regs` is a BAR0 handle
    /// of which the queue touches only `QTX_COMM_DBELL(index)`. Zeroes the
    /// descriptors.
    pub fn new(buf: D, regs: M, index: u16, count: u32, max_ring: u32) -> Result<Self> {
        check_geometry(index, MAX_TX_QUEUES, count, max_ring)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<TX_DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            tail: qtx_comm_dbell(usize::from(index)),
            index,
            node: None,
            vlan_l2tag2: false,
        })
    }

    /// Rebuild from a buffer and the reported [`state`](Self::state);
    /// `None` if the state is impossible for this ring. Touches nothing.
    pub fn from_parts(
        buf: D,
        regs: M,
        index: u16,
        count: u32,
        state: QueueState,
        node: Option<TxNode>,
    ) -> Option<Self> {
        check_geometry(index, MAX_TX_QUEUES, count, u32::MAX).ok()?;
        let mut ring = DescRing::new(buf, count, ConstShift::<TX_DESC_SHIFT>, RING_ALIGN).ok()?;
        ring.restore(state.head, state.rung, state.tail)
            .then_some(Self {
                ring,
                regs,
                tail: qtx_comm_dbell(usize::from(index)),
                index,
                node,
                vlan_l2tag2: false,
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
    /// Absolute queue index (`reg_idx`).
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
    /// Put an inserted VLAN tag in the context descriptor's `L2TAG2`
    /// (the outer tag) rather than `L2TAG1`: the ring flag
    /// `ICE_TX_RING_FLAGS_VLAN_L2TAG2` Linux sets in double VLAN mode
    /// (`ice_vsi_alloc_rings()`). [`Controller::start_tx_queue`](crate::ctrl::Controller::start_tx_queue)
    /// sets it from the VLAN mode.
    pub fn set_vlan_l2tag2(&mut self, on: bool) {
        self.vlan_l2tag2 = on;
    }

    /// Does an inserted tag go in `L2TAG2`?
    #[must_use]
    pub const fn vlan_l2tag2(&self) -> bool {
        self.vlan_l2tag2
    }

    /// The scheduler node firmware gave the queue (`None` until started).
    #[inline(always)]
    #[must_use]
    pub const fn node(&self) -> Option<TxNode> {
        self.node
    }
    /// Record (or forget) the scheduler node (the controller does).
    pub fn set_node(&mut self, node: Option<TxNode>) {
        self.node = node;
    }
    /// Free descriptors (`ICE_DESC_UNUSED()`).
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
    /// Has the tail moved since the last doorbell?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }

    /// Write the descriptors for one frame without ringing the doorbell
    /// (`ice_xmit_frame_ring()` with `xmit_more`). `segments` is walked
    /// twice, hence `Clone`.
    #[inline]
    pub fn enqueue<I>(&mut self, segments: I, flags: TxFlags) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let mut data = 0u32;
        let mut total = 0u64;
        for s in segments.clone() {
            if s.len > 0 {
                data = data.saturating_add(chunks(s.addr.0, s.len));
            }
            total += u64::from(s.len);
        }
        if total == 0 {
            return Err(Invalid::EmptyFrame.into());
        }
        let tso = matches!(flags.offload, Offload::Tso { .. });
        let outer = self.vlan_l2tag2 && flags.vlan.is_some();
        let need = data + u32::from(tso || outer) + GAP;
        let free = self.ring.free();
        if free < need {
            return Err(TxError::RingFull { need, free });
        }
        // ice_tx_csum() / ice_tso(): command bits and header offsets.
        let mut cmd = TxCmd(0);
        let mut offsets = TxOffsets::default();
        let mut ctx = None;
        let hdrs = match flags.offload {
            Offload::None => None,
            Offload::Checksum(h) => Some((h, false)),
            Offload::Tso { headers, mss } => {
                if mss < CTX_MIN_MSS {
                    return Err(Invalid::Tso {
                        len: total as u32,
                        mss,
                    }
                    .into());
                }
                Some((headers, true))
            }
        };
        if let Some((h, seg)) = hdrs {
            offsets = TxOffsets::from_bytes(h.l2, h.l3, h.l4_len).ok_or(Invalid::Offsets {
                l2: h.l2,
                l3: h.l3,
                l4: h.l4_len,
            })?;
            let iipt = match (h.ipv4, seg) {
                (true, true) => IIPT_IPV4_CSUM,
                (true, false) => IIPT_IPV4,
                (false, _) => IIPT_IPV6,
            };
            let l4t = match h.l4 {
                L4::Tcp => L4T_TCP,
                L4::Udp => L4T_UDP,
                L4::Sctp => L4T_SCTP,
            };
            cmd = cmd.with(TxCmd::IIPT, iipt).with(TxCmd::L4T, l4t);
            if let Offload::Tso { mss, .. } = flags.offload {
                let hdr = u64::from(h.l2) + u64::from(h.l3) + u64::from(h.l4_len);
                let len = total.saturating_sub(hdr);
                if len == 0 || len > u64::from(MAX_TSO_LEN) || h.l4 != L4::Tcp {
                    return Err(Invalid::Tso {
                        len: len as u32,
                        mss,
                    }
                    .into());
                }
                ctx = Some(TxCtx {
                    tso: Some(Tso {
                        len: len as u32,
                        mss,
                    }),
                    l2tag2: None,
                });
            }
        }
        // ice_tx_prepare_vlan_flags(): the outer tag goes in the context
        // descriptor's L2TAG2 in double VLAN mode, else in L2TAG1.
        let mut tag = 0;
        if outer {
            ctx.get_or_insert_with(TxCtx::default).l2tag2 = flags.vlan;
        } else if let Some(v) = flags.vlan {
            tag = v;
            cmd = cmd.with(TxCmd::IL2TAG1, 1);
        }
        let first = self.ring.tail();
        if let Some(c) = ctx {
            let slot = self.ring.claim().unwrap_or(first);
            self.ring.write(slot, &c.encode());
        }
        // ice_tx_map(): one descriptor per chunk; EOP | RS on the last.
        let mut last = first;
        let mut remaining = data;
        for seg in segments {
            let mut off = 0u32;
            let mut first_chunk_of_seg = true;
            while off < seg.len {
                let addr = seg.addr.0 + u64::from(off);
                let size = first_chunk(addr, seg.len - off, first_chunk_of_seg);
                first_chunk_of_seg = false;
                remaining -= 1;
                let mut c = cmd;
                if remaining == 0 {
                    c = TxCmd(c.0 | LAST_DESC_CMD);
                }
                let d = TxData {
                    addr,
                    cmd: c,
                    offsets,
                    size: size as u16,
                    l2tag1: tag,
                };
                let slot = self.ring.claim().unwrap_or(first);
                self.ring.write(slot, &d.encode());
                last = slot;
                off += size;
            }
        }
        let count = self
            .ring
            .tail()
            .0
            .wrapping_sub(first.0)
            .wrapping_add(self.ring.size())
            % self.ring.size();
        Ok(TxHandle { first, last, count })
    }

    /// Publish the tail: fence, one store to `QTX_COMM_DBELL`.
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

    /// Has hardware finished `handle` (`DTYPE_DESC_DONE` in its last
    /// descriptor)? One load and a compare, then a read fence if so.
    #[inline]
    #[must_use]
    pub fn is_done<B: Barrier + ?Sized>(&self, hal: &B, handle: &TxHandle) -> bool {
        let off = self.ring.offset(handle.last) + 8;
        let buf = self.ring.buffer();
        buf.sync_for_cpu(off, 1);
        let done = u64::from(buf.read_u8(off) & 0xF) == DTYPE_DESC_DONE;
        if done {
            hal.fence(Fence::DmaRead);
        }
        done
    }

    /// Reclaim `handle` if done (`ice_clean_tx_irq()`); handles come back
    /// in transmit order (`handle.first` must be the head).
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

    /// `ice_clean_tx_irq()`'s wake condition.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= WAKE_THRESHOLD
    }

    /// Back to empty (`ice_clean_tx_ring()`).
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
    /// Descriptor `slot`'s 16 bytes (tests, models).
    pub fn desc(&self, slot: Slot) -> [u8; TX_DESC_SIZE] {
        let mut d = [0u8; TX_DESC_SIZE];
        self.ring
            .buffer()
            .read_bytes(self.ring.offset(slot), &mut d);
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use crate::testbar::{Bar, with_bar};
    use crate::wire::desc::{CTX_MIN_MSS, DTYPE_CTX, tx_dtype};
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    type Q<'a> = TxQueue<&'a Bar, HostDma<Vec<u8>>>;

    fn queue(r: &Bar, count: u32) -> Q<'_> {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            r,
            0,
            count,
            8160,
        )
        .unwrap()
    }

    fn complete(q: &mut Q<'_>, slot: Slot) {
        let off = slot.0 as usize * 16 + 8;
        let b = q.ring.buffer().read_u8(off);
        q.ring.buffer_mut().write_u8(off, b | 0xF);
    }

    #[test]
    fn rejects_bad_rings() {
        with_bar(|r| {
            let bad = |count, len: usize, addr, idx| {
                TxQueue::new(
                    HostDma::new(vec![0u8; len], BusAddr(addr)),
                    r,
                    idx,
                    count,
                    8160,
                )
                .err()
                .unwrap()
            };
            assert!(matches!(
                bad(48, 4096, 0x1000, 0),
                Error::Invalid(Invalid::RingSize(48))
            ));
            assert!(matches!(
                bad(80, 4096, 0x1000, 0),
                Error::Invalid(Invalid::RingSize(80))
            ));
            assert!(matches!(
                bad(64, 512, 0x1000, 0),
                Error::Invalid(Invalid::BufferTooSmall { .. })
            ));
            assert!(matches!(
                bad(64, 1024, 0x1040, 0),
                Error::Invalid(Invalid::BufferMisaligned { align: 128 })
            ));
            assert!(matches!(
                bad(64, 1024, 0x1000, 16384),
                Error::Invalid(Invalid::QueueIndex(16384))
            ));
        });
    }

    #[test]
    fn frames_follow_ice_tx_map() {
        with_bar(|r| {
            let hal = NopHal::new();
            let mut q = queue(r, 64);
            let segs = [
                Segment::new(BusAddr(0x2000), 20_000),
                Segment::new(BusAddr(0x9000), 60),
            ];
            let flags = TxFlags {
                vlan: Some(5),
                ..TxFlags::default()
            };
            let h = q.transmit(&hal, segs.iter().copied(), flags).unwrap();
            // 20000 at a 4K-aligned address: 12288 + 7712, then 60.
            assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(2), 3));
            assert_eq!(r.word(qtx_comm_dbell(0).offset), 3);
            let d0 = TxData::decode(&q.desc(Slot(0)));
            assert_eq!((d0.addr, d0.size, d0.l2tag1), (0x2000, 12288, 5));
            assert!(d0.cmd.is_set(TxCmd::IL2TAG1) && !d0.cmd.is_set(TxCmd::EOP));
            let d2 = TxData::decode(&q.desc(Slot(2)));
            assert!(d2.cmd.is_set(TxCmd::EOP) && d2.cmd.is_set(TxCmd::RS));
            assert!(!q.reclaim(&hal, &h));
            complete(&mut q, Slot(2));
            assert!(q.reclaim(&hal, &h));
            assert_eq!(q.in_flight(), 0);
        });
    }

    #[test]
    fn tso_writes_a_context_descriptor() {
        with_bar(|r| {
            let hal = NopHal::new();
            let mut q = queue(r, 64);
            let headers = Headers {
                l2: 14,
                l3: 20,
                l4_len: 20,
                ipv4: true,
                l4: L4::Tcp,
            };
            let segs = [
                Segment::new(BusAddr(0x4000), 54),
                Segment::new(BusAddr(0x5000), 9000),
            ];
            let tso = TxFlags {
                vlan: None,
                offload: Offload::Tso { headers, mss: 1448 },
            };
            let handle = q.transmit(&hal, segs.iter().copied(), tso).unwrap();
            assert_eq!(handle.count, 3);
            let ctx = q.desc(Slot(0));
            assert_eq!(tx_dtype(&ctx), DTYPE_CTX);
            assert_eq!(
                TxCtx::decode(&ctx),
                TxCtx {
                    tso: Some(Tso {
                        len: 9000,
                        mss: 1448
                    }),
                    l2tag2: None
                }
            );
            let data = TxData::decode(&q.desc(Slot(1)));
            assert_eq!(data.cmd.get(TxCmd::IIPT), IIPT_IPV4_CSUM);
            assert_eq!(
                (data.offsets.maclen, data.offsets.iplen, data.offsets.l4len),
                (7, 5, 5)
            );
            let s = q.state();
            let (buf, regs) = q.into_buffers();
            let q2 = Q::from_parts(buf, regs, 0, 64, s, None).unwrap();
            assert_eq!(q2.state(), s);
            let small = TxFlags {
                vlan: None,
                offload: Offload::Tso {
                    headers,
                    mss: CTX_MIN_MSS - 1,
                },
            };
            assert!(matches!(
                queue(r, 64).enqueue(segs.iter().copied(), small),
                Err(TxError::Invalid(Invalid::Tso { .. }))
            ));
            assert!(matches!(
                queue(r, 64).enqueue(
                    [Segment::new(BusAddr(0), 0)].into_iter(),
                    TxFlags::default()
                ),
                Err(TxError::Invalid(Invalid::EmptyFrame))
            ));
        });
    }

    #[test]
    fn ring_full_keeps_the_slack() {
        with_bar(|r| {
            let hal = NopHal::new();
            let mut q = queue(r, 64);
            let one = [Segment::new(BusAddr(0x1000), 64)];
            let mut n = 0;
            while q
                .transmit(&hal, one.iter().copied(), TxFlags::default())
                .is_ok()
            {
                n += 1;
            }
            assert_eq!(n, 63 - (1 + GAP) + 1);
        });
    }
}
