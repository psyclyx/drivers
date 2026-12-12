//! The transmit data path: one TX ring and its completion ring (Linux
//! `bnxt.c` `bnxt_start_xmit()`, `bnxt_txr_db_kick()`, `__bnxt_poll_work()`
//! for `CMP_TYPE_TX_L2_CMP`/`_COAL_CMP`, `__bnxt_tx_int()`; `bnxt_xdp.c`
//! `bnxt_xmit_bd()`).
//!
//! [`TxQueue::post`] writes one send's BDs: short BDs only when no
//! offload is asked for, otherwise a long BD (two slots: `tx_bd` and
//! `tx_bd_ext`) then a short BD per further buffer. The first BD's opaque
//! carries its slot and BD count, which the completion echoes.
//! [`TxQueue::ring`] publishes every send posted since the last doorbell
//! ([`Fence::DmaWrite`](hw::Fence), one store). [`TxQueue::reap`] reads
//! the completion ring and releases the BDs the device is done with.
//! Nothing here waits, formats or takes a `Duration`.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Fault, Invalid};
use crate::queue::{BdRing, BdState, store, unexpected};
use crate::ring::{CmplRing, RingMem};
use crate::wire::bd::{
    TX_MAX_BD_CNT, first_flags, split_tx_opaque, tx, tx_bd, tx_bd_ext, tx_opaque,
};
use crate::wire::cmpl::{TxCmpl, cmp_type, entry_type};
use crate::wire::db::{DbOp, Doorbell};

/// What to ask of the device for one send.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// TCP/UDP checksum (`CHECKSUM_PARTIAL`: `TX_BD_FLAGS_TCP_UDP_CHKSUM`).
    pub l4_csum: bool,
    /// IPv4 header checksum (`TX_BD_FLAGS_IP_CKSUM`).
    pub ip_csum: bool,
    /// Insert this VLAN tag (`TX_BD_CFA_META_KEY_VLAN | vid`, TPID 0x8100).
    pub vlan: Option<u16>,
}

impl TxFlags {
    /// Does the send need a long BD?
    #[must_use]
    pub const fn needs_long(&self) -> bool {
        self.l4_csum || self.ip_csum || self.vlan.is_some()
    }
}

/// Why a send was not posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free slots (`bnxt_tx_avail()`).
    Full,
    /// No buffers, or more than [`TX_MAX_BD_CNT`] BDs.
    Segments,
    /// The frame is 9728 bytes or longer (no segmentation offload here),
    /// or a buffer is 64 KiB or longer ("Dropped oversize").
    TooLong,
    /// The ring has not been allocated on the device.
    NotAllocated,
}

/// A posted send.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// Its first slot.
    pub slot: u16,
    /// Slots it occupies.
    pub bds: u8,
}

/// What [`TxQueue::reap`] found: the device is done with `freed` more
/// BDs, oldest first. A caller that keeps its handles in order releases
/// every send whose BDs are now covered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxDone {
    /// BDs released by this completion.
    pub freed: u32,
    /// The first slot still outstanding.
    pub head: u16,
    /// `TX_CMP_FLAGS_ERROR` or a non-zero error field (Linux counts it and
    /// frees the send anyway).
    pub error: bool,
}

/// The firmware's names for a [`TxQueue`]'s rings and their doorbells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxIds {
    /// TX ring id.
    pub ring: u16,
    /// Completion ring id.
    pub cq: u16,
    /// TX doorbell.
    pub tx_db: Doorbell,
    /// Completion ring doorbell.
    pub cq_db: Doorbell,
}

/// Indices of a [`TxQueue`], to move it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxState {
    /// The BD ring.
    pub bds: BdState,
    /// Raw consumer index of the completion ring.
    pub cq_raw: u32,
    /// The toggle the last CQ notification carried.
    pub toggle: u8,
}

/// A TX ring with its completion ring: the unit of exclusive access on
/// the transmit path.
#[derive(Debug)]
pub struct TxQueue<M, D> {
    bar1: M,
    bds: BdRing<D>,
    cq: CmplRing<D>,
    ids: Option<TxIds>,
    toggle: u8,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// Bytes the BD ring of `1 << log` slots needs.
    #[must_use]
    pub const fn ring_bytes(log: u8) -> usize {
        BdRing::<D>::bytes(log)
    }
    /// Bytes a completion ring of `1 << log` entries needs (one entry per
    /// send at most: `log` of the BD ring suffices).
    #[must_use]
    pub const fn cq_bytes(log: u8) -> usize {
        CmplRing::<D>::bytes(log)
    }

    /// A queue of `1 << log` BD slots over `ring` and a completion ring of
    /// `1 << cq_log` entries over `cq` (both 4 KiB aligned), with `bar1`
    /// for its doorbells. Touches no register.
    pub fn new(ring: D, cq: D, bar1: M, log: u8, cq_log: u8) -> Result<Self, Invalid> {
        Ok(Self {
            bar1,
            bds: BdRing::new(ring, log)?,
            cq: CmplRing::new(cq, cq_log)?,
            ids: None,
            toggle: 0,
        })
    }

    /// A live queue rebuilt from its memory, the firmware's names and the
    /// indices [`state`](Self::state) reported (a queue moving between
    /// contexts, or a benchmark with no device). Touches no memory.
    pub fn from_parts(
        ring: D,
        cq: D,
        bar1: M,
        log: u8,
        cq_log: u8,
        ids: TxIds,
        st: TxState,
    ) -> Result<Self, Invalid> {
        Ok(Self {
            bar1,
            bds: BdRing::restore(ring, log, st.bds)?,
            cq: CmplRing::from_parts(cq, cq_log, st.cq_raw)?,
            ids: Some(ids),
            toggle: st.toggle,
        })
    }

    /// The indices.
    #[must_use]
    pub fn state(&self) -> TxState {
        TxState {
            bds: self.bds.state(),
            cq_raw: self.cq.raw(),
            toggle: self.toggle,
        }
    }
    /// The firmware's names, once allocated.
    #[must_use]
    pub const fn ids(&self) -> Option<TxIds> {
        self.ids
    }
    /// `log2` of the BD slots.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.bds.log()
    }
    /// `log2` of the completion ring.
    #[must_use]
    pub const fn cq_log_size(&self) -> u8 {
        self.cq.log_size()
    }
    /// Free BD slots.
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.bds.ring.free()
    }
    /// BDs posted and not completed.
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.bds.ring.len()
    }

    pub(crate) fn mems(&mut self, p5: bool) -> (RingMem, RingMem) {
        (self.bds.mem(p5), self.cq.mem(p5))
    }
    pub(crate) fn activate(&mut self, ids: TxIds) {
        self.ids = Some(ids);
    }
    /// Forget the device's names and every index (after RING_FREE).
    pub(crate) fn deactivate(&mut self) {
        self.ids = None;
        self.bds.reset();
        self.cq.reset();
        self.toggle = 0;
    }

    /// Write one send's BDs (`bnxt_start_xmit()` without push or GSO;
    /// `bnxt_xmit_bd()` when `flags` asks for nothing). No doorbell.
    #[inline]
    pub fn post(&mut self, segs: &[Segment], flags: TxFlags) -> Result<TxHandle, TxError> {
        if self.ids.is_none() {
            return Err(TxError::NotAllocated);
        }
        let long = flags.needs_long();
        let bds = segs.len() + usize::from(long);
        if segs.is_empty() || bds > TX_MAX_BD_CNT {
            return Err(TxError::Segments);
        }
        if bds as u32 > self.bds.ring.free() {
            return Err(TxError::Full);
        }
        let mut total: u32 = 0;
        for s in segs {
            if s.len > u32::from(u16::MAX) {
                return Err(TxError::TooLong);
            }
            total += s.len;
        }
        let Some(first) = first_flags(long, bds as u8, total, segs.len() == 1) else {
            return Err(TxError::TooLong);
        };
        let slot = self.bds.ring.tail().0 as u16;
        let s0 = segs[0];
        let opaque = tx_opaque(slot, bds as u8);
        // Free slots were checked, so no push below can fail.
        let _ = self
            .bds
            .push(&tx_bd(first, s0.len as u16, opaque, s0.addr.0));
        if long {
            let mut l = 0;
            if flags.l4_csum {
                l |= tx::L_TCP_UDP_CHKSUM;
            }
            if flags.ip_csum {
                l |= tx::L_IP_CKSUM;
            }
            let meta = match flags.vlan {
                Some(vid) => tx::META_KEY_VLAN | u32::from(vid & 0xfff),
                None => 0,
            };
            let _ = self.bds.push(&tx_bd_ext(l, 0, 0, meta));
        }
        let n = segs.len();
        for (i, s) in segs.iter().enumerate().skip(1) {
            let f = if i + 1 == n { tx::PACKET_END } else { 0 };
            let _ = self.bds.push(&tx_bd(f, s.len as u16, 0, s.addr.0));
        }
        Ok(TxHandle {
            slot,
            bds: bds as u8,
        })
    }

    /// Publish everything posted (`bnxt_txr_db_kick()`): `wmb()`, then one
    /// doorbell store of the producer index.
    #[inline]
    pub fn ring<B: Barrier + ?Sized>(&mut self, b: &B) {
        if let Some(ids) = self.ids
            && self.bds.needs_doorbell()
        {
            self.bds.ring_doorbell(b, &self.bar1, &ids.tx_db);
        }
    }

    /// [`post`](Self::post) then [`ring`](Self::ring).
    #[inline]
    pub fn transmit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        segs: &[Segment],
        flags: TxFlags,
    ) -> Result<TxHandle, TxError> {
        let h = self.post(segs, flags)?;
        self.ring(b);
        Ok(h)
    }

    /// The next TX completion, if the device wrote one: release the BDs it
    /// covers (`TX_OPAQUE_PROD()` for `TX_L2_CMP`, `sq_cons_idx` for
    /// `TX_L2_COAL_CMP`). A completion for a slot with nothing
    /// outstanding is a [`Fault::TxCompletion`] (Linux resets the ring).
    #[inline]
    pub fn reap<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Result<TxDone, Fault>> {
        let e = self.cq.next(b)?;
        let kind = entry_type(&e);
        let c = TxCmpl::decode(&e);
        let mask = self.bds.mask();
        let new_head = match kind {
            cmp_type::TX_L2 => {
                let (idx, bds) = split_tx_opaque(c.opaque);
                (u32::from(idx) + u32::from(bds)) & mask
            }
            cmp_type::TX_L2_COAL => c.sq_cons_idx & mask,
            other => return Some(Err(unexpected(other))),
        };
        let ring = self.bds.ring.ring();
        let head = ring.head().0;
        let freed = ring.distance(head, new_head);
        if freed > ring.len() || freed == 0 {
            return Some(Err(Fault::TxCompletion {
                slot: (c.opaque & 0xffff) as u16,
            }));
        }
        // In range by the check above.
        let _ = self.bds.ring.set_head(new_head);
        Some(Ok(TxDone {
            freed,
            head: new_head as u16,
            error: c.error || c.errors != 0,
        }))
    }

    /// Note the toggle a CQ notification carried (P7 echoes it in the arm).
    #[inline]
    pub fn note_toggle(&mut self, toggle: u8) {
        self.toggle = toggle;
    }

    /// Tell the device how far the completion ring was read, without
    /// re-arming (`DBR_TYPE_CQ`, `BNXT_DB_CQ`).
    #[inline]
    pub fn update<B: Barrier + ?Sized>(&self, b: &B) {
        if let Some(ids) = self.ids {
            b.fence(Fence::DmaWrite);
            store(&self.bar1, &ids.cq_db, self.cq.raw(), DbOp::Update);
        }
    }

    /// Consumer index and re-arm: the next completion notifies the NQ
    /// (`DBR_TYPE_CQ_ARMALL`) or raises the vector (`BNXT_DB_CQ_ARM`).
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

    /// Give back the BD ring and the completion ring.
    pub fn into_buffers(self) -> (D, D) {
        (self.bds.ring.into_buffer(), self.cq.into_buffer())
    }

    /// The completion ring's memory (a benchmark standing in for the device).
    pub fn cq_buffer_mut(&mut self) -> &mut D {
        self.cq.buffer_mut()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::bd::{BD_SIZE, TxBdWord};
    use crate::wire::cmpl::v_for;
    use crate::wire::db::{DbFormat, DbRing};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q = TxQueue<ArrayMmio<0x200>, HostDma<Vec<u8>>>;

    fn queue(format: DbFormat) -> Q {
        let mut q = Q::new(
            HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000)),
            HostDma::new(vec![0u8; 4096], BusAddr(0x20_0000)),
            ArrayMmio::new(),
            4,
            4,
        )
        .unwrap();
        q.activate(TxIds {
            ring: 5,
            cq: 6,
            tx_db: Doorbell::new(format, DbRing::Tx, 1, 5, 4, 0x100),
            cq_db: Doorbell::new(format, DbRing::Cq, 1, 6, 4, 0x100),
        });
        q
    }

    fn word(q: &Q, slot: usize) -> TxBdWord {
        let b = q.bds.ring.buffer();
        TxBdWord::decode(b.read_u32_le(slot * BD_SIZE))
    }

    #[test]
    fn short_and_long_sends() {
        let mut q = queue(DbFormat::Legacy { double: false });
        let hal = NopHal::new();
        let s = |a, l| Segment::new(BusAddr(a), l);
        let h = q
            .transmit(&hal, &[s(0x1000, 60)], TxFlags::default())
            .unwrap();
        assert_eq!((h.slot, h.bds), (0, 1));
        let w = word(&q, 0);
        assert!(!w.long && w.end && w.bds == 1 && w.len == 60);
        assert_eq!(q.bar1.read32(0x80), 1, "DB_KEY_TX | 1");
        let h = q
            .post(
                &[s(0x2000, 100), s(0x3000, 1400)],
                TxFlags {
                    l4_csum: true,
                    ..TxFlags::default()
                },
            )
            .unwrap();
        assert_eq!((h.slot, h.bds), (1, 3));
        let w = word(&q, 1);
        assert!(w.long && !w.end && w.bds == 3 && w.len == 100);
        assert_eq!(
            q.bds.ring.buffer().read_u32_le(2 * 16),
            tx::L_TCP_UDP_CHKSUM
        );
        assert!(word(&q, 3).end);
        q.ring(&hal);
        assert_eq!(q.bar1.read32(0x80), 4);
        assert_eq!(q.in_flight(), 4);
    }

    #[test]
    fn completions_release_in_order() {
        let mut q = queue(DbFormat::P5);
        let hal = NopHal::new();
        let s = Segment::new(BusAddr(0x1000), 64);
        for _ in 0..3 {
            q.transmit(&hal, &[s], TxFlags::default()).unwrap();
        }
        let mut cmpl = |n: u32, opaque| {
            let e = TxCmpl {
                kind: 0,
                opaque,
                error: false,
                errors: 0,
                sq_cons_idx: 0,
            }
            .encode(v_for(n, 16));
            q.cq.buffer_mut().write_bytes(n as usize * 16, &e);
        };
        cmpl(0, tx_opaque(0, 1));
        cmpl(1, tx_opaque(1, 1));
        let d = q.reap(&hal).unwrap().unwrap();
        assert_eq!((d.freed, d.head), (1, 1));
        let d = q.reap(&hal).unwrap().unwrap();
        assert_eq!((d.freed, d.head), (1, 2));
        assert!(q.reap(&hal).is_none());
        // A completion for a slot already released is a fault.
        let mut q2 = q;
        let e = TxCmpl {
            kind: 0,
            opaque: tx_opaque(0, 1),
            error: false,
            errors: 0,
            sq_cons_idx: 0,
        }
        .encode(true);
        q2.cq.buffer_mut().write_bytes(2 * 16, &e);
        assert!(matches!(
            q2.reap(&hal),
            Some(Err(Fault::TxCompletion { .. }))
        ));
    }

    #[test]
    fn full_and_bad_sends_are_refused() {
        let mut q = queue(DbFormat::P5);
        let s = Segment::new(BusAddr(0x1000), 64);
        for _ in 0..15 {
            q.post(&[s], TxFlags::default()).unwrap();
        }
        assert_eq!(q.post(&[s], TxFlags::default()), Err(TxError::Full));
        let mut q = queue(DbFormat::P5);
        assert_eq!(q.post(&[], TxFlags::default()), Err(TxError::Segments));
        let big = Segment::new(BusAddr(0x1000), 9728);
        assert_eq!(q.post(&[big], TxFlags::default()), Err(TxError::TooLong));
    }
}
