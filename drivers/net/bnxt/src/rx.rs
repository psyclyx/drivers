//! The receive data path: one RX ring, its optional aggregation ring and
//! their completion ring (Linux `bnxt.c` `bnxt_alloc_rx_data()`,
//! `bnxt_rx_pkt()`, `bnxt_agg_bufs_valid()`, `__bnxt_poll_work()`,
//! `bnxt_init_one_rx_ring_rxbd()`).
//!
//! [`RxQueue::post`] puts a buffer in the next RX slot (its opaque is the
//! slot); [`RxQueue::ring`] publishes the posted buffers. A frame is two
//! completion entries, the second holding the valid bit Linux checks
//! first, followed by one entry per aggregation buffer when the frame
//! did not fit. [`RxQueue::receive`] returns a frame only once all of its
//! entries are valid; [`RxQueue::take_agg`] then yields its aggregation
//! buffers in order. Completions arrive in posting order: a completion
//! for another slot is a [`Fault::RxOpaque`] (Linux resets the ring).
//! TPA (LRO/GRO) is not enabled, so its completions are faults too.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Fault, Invalid};
use crate::queue::{BdRing, BdState, store, unexpected};
use crate::ring::{CmplRing, RingMem};
use crate::wire::bd::rx_bd;
use crate::wire::cmpl::{AggCmpl, RxCmpl, cmp_type, entry_type, rx_flags2};
use crate::wire::db::{DbOp, Doorbell};

/// A received frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rx {
    /// The slot whose buffer holds it (the caller re-posts or replaces it).
    pub slot: u16,
    /// Bytes in that buffer (the whole frame when `agg_bufs` is zero).
    pub len: u16,
    /// `RX_CMP_L2_ERRORS` bits when the frame is bad (Linux drops it and
    /// reuses the buffer).
    pub error: Option<u32>,
    /// The device verified the L4 checksum (`RX_CMP_L4_CS_OK()`).
    pub l4_csum_ok: bool,
    /// The RSS hash, when valid.
    pub rss_hash: Option<u32>,
    /// The stripped VLAN TCI (`RX_CMP_FLAGS2_META_FORMAT_VLAN`).
    pub vlan: Option<u16>,
    /// Aggregation buffers that follow ([`RxQueue::take_agg`]).
    pub agg_bufs: u8,
}

/// One aggregation buffer of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxAgg {
    /// Its aggregation slot.
    pub slot: u16,
    /// Bytes in it.
    pub len: u16,
}

/// Why a buffer was not posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxError {
    /// The ring is full.
    Full,
    /// The queue has no aggregation ring.
    NoAgg,
    /// The buffer is 64 KiB or longer.
    TooLong,
}

/// The firmware's names for an [`RxQueue`]'s rings and their doorbells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxIds {
    /// RX ring id.
    pub ring: u16,
    /// Completion ring id.
    pub cq: u16,
    /// Aggregation ring id.
    pub agg: Option<u16>,
    /// Ring group (before P5).
    pub group: Option<u32>,
    /// RX doorbell.
    pub rx_db: Doorbell,
    /// Completion ring doorbell.
    pub cq_db: Doorbell,
    /// Aggregation ring doorbell.
    pub agg_db: Option<Doorbell>,
}

/// Indices of an [`RxQueue`], to move it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxState {
    /// The RX ring.
    pub bds: BdState,
    /// The aggregation ring.
    pub agg: BdState,
    /// Raw consumer index of the completion ring.
    pub cq_raw: u32,
    /// The toggle the last CQ notification carried.
    pub toggle: u8,
    /// Aggregation entries of the last frame not yet taken.
    pub pending_agg: u8,
}

/// An RX ring (and aggregation ring) with its completion ring: the unit
/// of exclusive access on the receive path.
#[derive(Debug)]
pub struct RxQueue<M, D> {
    bar1: M,
    bds: BdRing<D>,
    agg: Option<BdRing<D>>,
    cq: CmplRing<D>,
    buf_size: u16,
    agg_size: u16,
    ids: Option<RxIds>,
    toggle: u8,
    pending_agg: u8,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// Bytes an RX (or aggregation) ring of `1 << log` slots needs.
    #[must_use]
    pub const fn ring_bytes(log: u8) -> usize {
        BdRing::<D>::bytes(log)
    }
    /// Bytes a completion ring of `1 << log` entries needs (two per frame
    /// plus one per aggregation buffer: one more `log` than the RX ring,
    /// as Linux sizes `cp_ring_size`).
    #[must_use]
    pub const fn cq_bytes(log: u8) -> usize {
        CmplRing::<D>::bytes(log)
    }

    /// A queue of `1 << log` RX slots of `buf_size` bytes over `ring`
    /// and a completion ring of `1 << cq_log` entries over `cq` (4 KiB
    /// aligned), with `bar1` for its doorbells. Touches no register.
    pub fn new(
        ring: D,
        cq: D,
        bar1: M,
        log: u8,
        cq_log: u8,
        buf_size: u16,
    ) -> Result<Self, Invalid> {
        Ok(Self {
            bar1,
            bds: BdRing::new(ring, log)?,
            agg: None,
            cq: CmplRing::new(cq, cq_log)?,
            buf_size,
            agg_size: 0,
            ids: None,
            toggle: 0,
            pending_agg: 0,
        })
    }

    /// Add an aggregation ring of `1 << log` slots of `buf_size` bytes
    /// (`BNXT_FLAG_AGG_RINGS`, for frames larger than an RX buffer).
    /// Before allocation only.
    pub fn with_agg(mut self, ring: D, log: u8, buf_size: u16) -> Result<Self, Invalid> {
        if self.ids.is_some() {
            return Err(Invalid::Allocated);
        }
        self.agg = Some(BdRing::new(ring, log)?);
        self.agg_size = buf_size;
        Ok(self)
    }

    /// A live queue rebuilt from its memory, the firmware's names and the
    /// indices [`state`](Self::state) reported. Touches no memory.
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        ring: D,
        cq: D,
        agg: Option<(D, u8, u16)>,
        bar1: M,
        log: u8,
        cq_log: u8,
        buf_size: u16,
        ids: RxIds,
        st: RxState,
    ) -> Result<Self, Invalid> {
        let (agg, agg_size) = match agg {
            Some((buf, alog, size)) => (Some(BdRing::restore(buf, alog, st.agg)?), size),
            None => (None, 0),
        };
        Ok(Self {
            bar1,
            bds: BdRing::restore(ring, log, st.bds)?,
            agg,
            cq: CmplRing::from_parts(cq, cq_log, st.cq_raw)?,
            buf_size,
            agg_size,
            ids: Some(ids),
            toggle: st.toggle,
            pending_agg: st.pending_agg,
        })
    }

    /// The indices.
    #[must_use]
    pub fn state(&self) -> RxState {
        RxState {
            bds: self.bds.state(),
            agg: self.agg.as_ref().map(BdRing::state).unwrap_or_default(),
            cq_raw: self.cq.raw(),
            toggle: self.toggle,
            pending_agg: self.pending_agg,
        }
    }
    /// The firmware's names, once allocated.
    #[must_use]
    pub const fn ids(&self) -> Option<RxIds> {
        self.ids
    }
    /// `log2` of the RX slots.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.bds.log()
    }
    /// `log2` of the completion ring.
    #[must_use]
    pub const fn cq_log_size(&self) -> u8 {
        self.cq.log_size()
    }
    /// `log2` of the aggregation slots, if there is a ring.
    #[must_use]
    pub fn agg_log_size(&self) -> Option<u8> {
        self.agg.as_ref().map(BdRing::log)
    }
    /// The RX buffer size (`rx_buf_use_size`).
    #[must_use]
    pub const fn buf_size(&self) -> u16 {
        self.buf_size
    }
    /// The aggregation buffer size (`rx_page_size`).
    #[must_use]
    pub const fn agg_buf_size(&self) -> u16 {
        self.agg_size
    }
    /// RX slots that can still be posted.
    #[must_use]
    pub const fn missing(&self) -> u32 {
        self.bds.ring.free()
    }
    /// Aggregation slots that can still be posted.
    #[must_use]
    pub fn agg_missing(&self) -> u32 {
        self.agg.as_ref().map_or(0, |a| a.ring.free())
    }
    /// The slot the next [`post`](Self::post) fills.
    #[must_use]
    pub const fn next_slot(&self) -> u16 {
        self.bds.ring.tail().0 as u16
    }
    /// The slot the next [`post_agg`](Self::post_agg) fills.
    #[must_use]
    pub fn next_agg_slot(&self) -> Option<u16> {
        self.agg.as_ref().map(|a| a.ring.tail().0 as u16)
    }

    pub(crate) fn mems(&mut self, p5: bool) -> (RingMem, RingMem, Option<RingMem>) {
        let agg = self.agg.as_mut().map(|a| a.mem(p5));
        (self.bds.mem(p5), self.cq.mem(p5), agg)
    }
    pub(crate) fn activate(&mut self, ids: RxIds) {
        self.ids = Some(ids);
    }
    /// Forget the device's names and every index (after RING_FREE).
    pub(crate) fn deactivate(&mut self) {
        self.ids = None;
        self.bds.reset();
        if let Some(a) = self.agg.as_mut() {
            a.reset();
        }
        self.cq.reset();
        self.toggle = 0;
        self.pending_agg = 0;
    }

    /// Put `buf` in the next RX slot (`bnxt_alloc_rx_data()`); returns
    /// the slot. No doorbell.
    #[inline]
    pub fn post(&mut self, buf: Segment) -> Result<u16, RxError> {
        let len = u16::try_from(buf.len).map_err(|_| RxError::TooLong)?;
        let slot = self.bds.ring.tail().0;
        self.bds
            .push(&rx_bd(false, len, slot, buf.addr.0))
            .ok_or(RxError::Full)?;
        Ok(slot as u16)
    }

    /// Put `buf` in the next aggregation slot (`bnxt_alloc_rx_netmem()`).
    #[inline]
    pub fn post_agg(&mut self, buf: Segment) -> Result<u16, RxError> {
        let len = u16::try_from(buf.len).map_err(|_| RxError::TooLong)?;
        let agg = self.agg.as_mut().ok_or(RxError::NoAgg)?;
        let slot = agg.ring.tail().0;
        agg.push(&rx_bd(true, len, slot, buf.addr.0))
            .ok_or(RxError::Full)?;
        Ok(slot as u16)
    }

    /// Publish posted buffers: aggregation ring first, as Linux does
    /// ("If we have agg rings, post agg buffers first"), each a `wmb()`
    /// and one doorbell store.
    #[inline]
    pub fn ring<B: Barrier + ?Sized>(&mut self, b: &B) {
        let Some(ids) = self.ids else { return };
        if let (Some(a), Some(db)) = (self.agg.as_mut(), ids.agg_db)
            && a.needs_doorbell()
        {
            a.ring_doorbell(b, &self.bar1, &db);
        }
        if self.bds.needs_doorbell() {
            self.bds.ring_doorbell(b, &self.bar1, &ids.rx_db);
        }
    }

    /// The next frame, if the device wrote all of its completion entries.
    /// Aggregation buffers of the previous frame that were not taken are
    /// released first (their slots free, their buffers the caller's).
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Result<Rx, Fault>> {
        while self.pending_agg > 0 {
            match self.take_agg(b)? {
                Ok(_) => {}
                Err(e) => return Some(Err(e)),
            }
        }
        if !self.cq.valid(0) {
            return None;
        }
        b.fence(Fence::DmaRead);
        let e0 = self.cq.read(0);
        let kind = entry_type(&e0);
        match kind {
            cmp_type::RX_L2 | cmp_type::RX_L2_V3 => {}
            other => {
                self.cq.advance(1);
                return Some(Err(unexpected(other)));
            }
        }
        // RX_CMP_VALID(rxcmp1): the second entry, then the last aggregation
        // entry (bnxt_agg_bufs_valid()), before using any of them.
        if !self.cq.valid(1) {
            return None;
        }
        b.fence(Fence::DmaRead);
        let c = RxCmpl::decode(&e0, &self.cq.read(1));
        if c.agg_bufs > 0 && !self.cq.valid(1 + u32::from(c.agg_bufs)) {
            return None;
        }
        let want = self.bds.ring.head().0 as u16;
        if self.bds.ring.is_empty() || c.opaque & 0xffff != u32::from(want) {
            self.cq.advance(2 + u32::from(c.agg_bufs));
            return Some(Err(Fault::RxOpaque {
                got: c.opaque,
                want,
            }));
        }
        self.cq.advance(2);
        let _ = self.bds.ring.pop();
        self.pending_agg = c.agg_bufs;
        Some(Ok(Rx {
            slot: want,
            len: c.len,
            error: c.is_l2_error().then_some(c.errors),
            l4_csum_ok: c.l4_csum_ok(),
            rss_hash: (c.flags & RxCmpl::RSS_VALID != 0).then_some(c.rss_hash),
            vlan: (c.flags2 & rx_flags2::META_FORMAT_VLAN != 0).then_some(c.meta as u16),
            agg_bufs: c.agg_bufs,
        }))
    }

    /// The next aggregation buffer of the frame [`receive`](Self::receive)
    /// returned, in order; `None` when it has no more.
    #[inline]
    pub fn take_agg<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Result<RxAgg, Fault>> {
        if self.pending_agg == 0 {
            return None;
        }
        let e = self.cq.next(b)?;
        self.pending_agg -= 1;
        if entry_type(&e) != cmp_type::RX_AGG {
            return Some(Err(unexpected(entry_type(&e))));
        }
        let c = AggCmpl::decode(&e);
        let Some(agg) = self.agg.as_mut() else {
            return Some(Err(unexpected(cmp_type::RX_AGG)));
        };
        let want = agg.ring.head().0;
        if agg.ring.is_empty() || c.opaque & 0xffff != want {
            return Some(Err(Fault::RxOpaque {
                got: c.opaque,
                want: want as u16,
            }));
        }
        let _ = agg.ring.pop();
        Some(Ok(RxAgg {
            slot: want as u16,
            len: c.len,
        }))
    }

    /// Note the toggle a CQ notification carried (P7 echoes it in the arm).
    #[inline]
    pub fn note_toggle(&mut self, toggle: u8) {
        self.toggle = toggle;
    }

    /// Tell the device how far the completion ring was read, without
    /// re-arming.
    #[inline]
    pub fn update<B: Barrier + ?Sized>(&self, b: &B) {
        if let Some(ids) = self.ids {
            b.fence(Fence::DmaWrite);
            store(&self.bar1, &ids.cq_db, self.cq.raw(), DbOp::Update);
        }
    }

    /// Consumer index and re-arm.
    #[inline]
    pub fn rearm<B: Barrier + ?Sized>(&self, b: &B) {
        if let Some(ids) = self.ids {
            b.fence(Fence::DmaWrite);
            store(
                &self.bar1,
                &ids.cq_db,
                self.cq.raw(),
                DbOp::Arm {
                    toggle: self.toggle,
                },
            );
        }
    }

    /// Give back the RX ring, the completion ring and the aggregation ring.
    pub fn into_buffers(self) -> (D, D, Option<D>) {
        (
            self.bds.ring.into_buffer(),
            self.cq.into_buffer(),
            self.agg.map(|a| a.ring.into_buffer()),
        )
    }

    /// The completion ring's memory (a benchmark standing in for the device).
    pub fn cq_buffer_mut(&mut self) -> &mut D {
        self.cq.buffer_mut()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmpl::v_for;
    use crate::wire::db::{DbFormat, DbRing};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = RxQueue<ArrayMmio<0x200>, HostDma<Vec<u8>>>;

    fn queue() -> Q {
        let buf = |a| HostDma::new(vec![0u8; 4096], BusAddr(a));
        let mut q = Q::new(buf(0x10_0000), buf(0x20_0000), ArrayMmio::new(), 3, 5, 2048)
            .unwrap()
            .with_agg(buf(0x30_0000), 3, 4096)
            .unwrap();
        let f = DbFormat::Legacy { double: false };
        q.activate(RxIds {
            ring: 1,
            cq: 2,
            agg: Some(3),
            group: Some(0),
            rx_db: Doorbell::new(f, DbRing::Rx, 0, 1, 3, 0),
            cq_db: Doorbell::new(f, DbRing::Cq, 0, 2, 5, 0),
            agg_db: Some(Doorbell::new(f, DbRing::Rx, 1, 3, 3, 0)),
        });
        q
    }

    fn put(q: &mut Q, n: &mut u32, e: &[u8; 16]) {
        let off = (*n as usize & 31) * 16;
        let mut e = *e;
        e[8] = (e[8] & !1) | u8::from(v_for(*n, 32));
        q.cq.buffer_mut().write_bytes(off, &e);
        *n += 1;
    }

    #[allow(clippy::many_single_char_names)]
    #[test]
    fn frames_with_and_without_aggregation_buffers() {
        let mut q = queue();
        let hal = NopHal::new();
        for i in 0..4u64 {
            assert_eq!(
                q.post(Segment::new(BusAddr(0x1000 * i), 2048)),
                Ok(i as u16)
            );
            q.post_agg(Segment::new(BusAddr(0x8000 + 0x1000 * i), 4096))
                .unwrap();
        }
        q.ring(&hal);
        assert_eq!(q.bar1.read32(0x80), 0x1000_0004, "agg doorbell (index 1)");
        assert_eq!(q.bar1.read32(0x0), 0x1000_0004, "rx doorbell");
        let mut n = 0;
        let c = RxCmpl {
            kind: cmp_type::RX_L2,
            len: 64,
            opaque: 0,
            flags2: rx_flags2::L4_CS_CALC,
            ..RxCmpl::default()
        };
        let (a, b) = c.encode(false);
        put(&mut q, &mut n, &a);
        assert!(q.receive(&hal).is_none(), "second entry not yet valid");
        put(&mut q, &mut n, &b);
        let r = q.receive(&hal).unwrap().unwrap();
        assert_eq!((r.slot, r.len, r.agg_bufs), (0, 64, 0));
        assert!(r.l4_csum_ok && r.error.is_none());
        // A jumbo frame: two aggregation buffers.
        let c = RxCmpl {
            kind: cmp_type::RX_L2,
            len: 2048,
            opaque: 1,
            agg_bufs: 2,
            ..RxCmpl::default()
        };
        let (a, b) = c.encode(false);
        put(&mut q, &mut n, &a);
        put(&mut q, &mut n, &b);
        put(
            &mut q,
            &mut n,
            &AggCmpl {
                len: 4096,
                opaque: 0,
            }
            .encode(false),
        );
        assert!(q.receive(&hal).is_none(), "last aggregation entry missing");
        put(
            &mut q,
            &mut n,
            &AggCmpl {
                len: 100,
                opaque: 1,
            }
            .encode(false),
        );
        let r = q.receive(&hal).unwrap().unwrap();
        assert_eq!((r.slot, r.agg_bufs), (1, 2));
        assert_eq!(q.take_agg(&hal), Some(Ok(RxAgg { slot: 0, len: 4096 })));
        assert_eq!(q.take_agg(&hal), Some(Ok(RxAgg { slot: 1, len: 100 })));
        assert_eq!(q.take_agg(&hal), None);
        assert_eq!(q.state().cq_raw, 6);
    }

    #[test]
    fn an_out_of_order_completion_is_a_fault() {
        let mut q = queue();
        let hal = NopHal::new();
        q.post(Segment::new(BusAddr(0x1000), 2048)).unwrap();
        let mut n = 0;
        let (a, b) = RxCmpl {
            kind: cmp_type::RX_L2,
            len: 64,
            opaque: 3,
            ..RxCmpl::default()
        }
        .encode(false);
        put(&mut q, &mut n, &a);
        put(&mut q, &mut n, &b);
        assert_eq!(
            q.receive(&hal),
            Some(Err(Fault::RxOpaque { got: 3, want: 0 }))
        );
        assert!(q.receive(&hal).is_none());
    }
}
