//! The transmit data path: one send queue and its completion queue
//! (Linux `en_tx.c` `mlx5e_sq_xmit_wqe()`, `mlx5e_txwqe_complete()`,
//! `mlx5e_poll_tx_cq()`; `en/txrx.h` `mlx5e_notify_hw()`,
//! `mlx5e_txqsq_get_next_pi()`, `mlx5e_post_nop()`).
//!
//! A send is a control segment, an Ethernet segment and one data
//! segment per caller buffer. [`TxQueue::post`] writes it, padding the
//! ring end with NOPs so it never wraps; [`TxQueue::ring`] publishes
//! everything posted since the last doorbell (CQ-update flag on the
//! last WQE, a [`Fence::DmaWrite`], the doorbell record, another fence,
//! the first eight bytes of the last control segment to the UAR's
//! BlueFlame register). [`TxQueue::reap`] reports completions. Nothing
//! here waits, formats or takes a `Duration`.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::cq::{Cq, DBR_BYTES};
use crate::error::Invalid;
use crate::regs::{ADAPTER_PAGE_SIZE, BF, UAR_PAGES, be_pair};
use crate::wire::commands::Pas;
use crate::wire::cqe::opcode;
use crate::wire::wqe::{
    CTRL_CQ_UPDATE, CTRL_DS_MASK, CTRL_FM_CE_SE, CtrlSeg, DataSeg, ETH_WQE_L3_CSUM,
    ETH_WQE_L4_CSUM, EthSeg, HEADER_DS, INL_HDR_START_SZ, MAX_DATA_SEGS, MAX_INLINE_HEADER,
    OPCODE_LSO, OPCODE_NOP, OPCODE_SEND, SEND_WQE_BB, SEND_WQE_DS, SEND_WQE_SHIFT, lso_ds,
    wqebbs_for,
};
use crate::wq::{self, MAX_LOG_SIZE};

/// Offset of the send doorbell counter in the WQ doorbell record
/// (`wq->db = &wq->db[MLX5_SND_DBR]`).
const SND_DBR: usize = 4;

/// What to ask of the device for one send.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxFlags {
    /// Compute the IPv4 header checksum and the TCP/UDP checksum
    /// (`CHECKSUM_PARTIAL`: `MLX5_ETH_WQE_L3_CSUM | MLX5_ETH_WQE_L4_CSUM`).
    pub csum: bool,
}

/// Why a send was not posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free slots (`mlx5e_wqc_has_room_for()` false).
    Full,
    /// No buffers, or more than one WQE can carry.
    Segments,
    /// The queue has not been created on the device.
    NotCreated,
    /// An LSO send the queue cannot post: a header outside
    /// 2..=[`MAX_INLINE_HEADER`] bytes, an MSS of zero, more bytes than
    /// the device segments (`max_lso_cap`), or a device without LSO.
    Lso,
}

/// `cs_flags` for `flags` (`mlx5e_txwqe_build_eseg_csum()`).
#[inline(always)]
const fn csum_flags(flags: TxFlags) -> u8 {
    if flags.csum {
        ETH_WQE_L3_CSUM | ETH_WQE_L4_CSUM
    } else {
        0
    }
}

/// A posted send: free its buffers when [`TxQueue::reap`] reports a
/// counter at or past `counter`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// The WQE's producer counter (its CQE's `wqe_counter`).
    pub counter: u16,
    /// Basic blocks it occupies.
    pub wqebbs: u8,
}

/// What [`TxQueue::reap`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDone {
    /// Every send up to and including `counter` completed.
    Sent {
        /// The last completed WQE.
        counter: u16,
    },
    /// The send at `counter` failed (`MLX5_CQE_REQ_ERR`); the SQ is in
    /// error and must be recovered (Linux `mlx5e_tx_err_cqe_work()`:
    /// MODIFY_SQ ERR → RST → RDY, [`TxQueue::reset`] between).
    Error {
        /// The failed WQE.
        counter: u16,
        /// `syndrome`.
        syndrome: u8,
        /// `vendor_err_synd`.
        vendor: u8,
    },
}

/// Ring indices of a [`TxQueue`], to move it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxState {
    /// Producer counter.
    pub pc: u16,
    /// Consumer counter.
    pub cc: u16,
    /// Producer counter at the last doorbell.
    pub rung: u16,
    /// CQ consumer counter.
    pub cq_cc: u32,
    /// CQ arm sequence number.
    pub arm_sn: u32,
}

/// What the device named a [`TxQueue`]'s objects, and the UAR and
/// memory key its doorbells and data segments use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxIds {
    /// SQ number.
    pub sqn: u32,
    /// CQ number.
    pub cqn: u32,
    /// Data segments' `lkey`.
    pub lkey: u32,
    /// UAR page index.
    pub uar: u32,
}

/// A send queue with its completion queue.
#[derive(Debug)]
pub struct TxQueue<M, D> {
    regs: M,
    sq: D,
    log_size: u8,
    pc: u16,
    cc: u16,
    rung: u16,
    last: Option<u16>,
    pub(crate) cq: Cq<D>,
    pub(crate) sqn: Option<u32>,
    pub(crate) lkey: u32,
    pub(crate) uar: u32,
    /// The most bytes one LSO send may carry (`1 << max_lso_cap`; 0: no LSO).
    pub(crate) max_lso: u32,
}

impl<M: Mmio, D: DmaBuffer> TxQueue<M, D> {
    /// Bytes the send ring of `1 << log_size` blocks needs (ring and
    /// doorbell record).
    #[must_use]
    pub const fn sq_bytes(log_size: u8) -> usize {
        (SEND_WQE_BB << log_size) + DBR_BYTES
    }
    /// Bytes its CQ needs (one CQE per block: `log_cq_size = log_sq_size`).
    #[must_use]
    pub const fn cq_bytes(log_size: u8) -> usize {
        Cq::<D>::bytes(log_size)
    }

    /// A queue of `1 << log_size` send blocks over `sq` and `cq` (both
    /// 4 KiB aligned), with `regs` for its doorbells. Touches no register.
    pub fn new(sq: D, cq: D, regs: M, log_size: u8) -> Result<Self, Invalid> {
        let mut q = Self::attach(sq, Cq::new(cq, log_size)?, regs, log_size)?;
        q.zero_dbr();
        Ok(q)
    }

    /// A live queue rebuilt from its memory, the device's names
    /// ([`ids`](Self::ids)) and the indices [`state`](Self::state)
    /// reported: a queue moving between contexts, or a benchmark with no
    /// device. Indices no queue of this size can be in are refused.
    /// Touches no memory.
    pub fn from_parts(
        sq: D,
        cq: D,
        regs: M,
        log_size: u8,
        ids: TxIds,
        st: TxState,
    ) -> Result<Self, Invalid> {
        let cq = Cq::from_parts(cq, log_size, Some(ids.cqn), st.cq_cc, st.arm_sn)?;
        let mut q = Self::attach(sq, cq, regs, log_size)?;
        if wq::in_flight(st.pc, st.cc) > q.size()
            || wq::in_flight(st.rung, st.cc) > wq::in_flight(st.pc, st.cc)
        {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: log_size,
            });
        }
        q.pc = st.pc;
        q.cc = st.cc;
        q.rung = st.rung;
        q.sqn = Some(ids.sqn);
        q.lkey = ids.lkey;
        q.uar = ids.uar;
        Ok(q)
    }

    fn attach(sq: D, cq: Cq<D>, regs: M, log_size: u8) -> Result<Self, Invalid> {
        if log_size == 0 || log_size > MAX_LOG_SIZE {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: MAX_LOG_SIZE,
            });
        }
        let need = Self::sq_bytes(log_size);
        if sq.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: sq.len(),
            });
        }
        if !sq.bus_addr().is_aligned(ADAPTER_PAGE_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: ADAPTER_PAGE_SIZE as u64,
            });
        }
        Ok(Self {
            regs,
            sq,
            log_size,
            pc: 0,
            cc: 0,
            rung: 0,
            last: None,
            cq,
            sqn: None,
            lkey: 0,
            uar: 0,
            max_lso: 0,
        })
    }

    fn zero_dbr(&mut self) {
        let at = SEND_WQE_BB << self.log_size;
        self.sq.zero(at, 8);
        self.sq.sync_for_device(at, 8);
    }

    /// `log2` of the ring size in blocks.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.log_size
    }
    const fn size(&self) -> u32 {
        1 << self.log_size
    }
    /// The SQ number, once created.
    #[must_use]
    pub const fn sqn(&self) -> Option<u32> {
        self.sqn
    }
    /// The CQ number, once created.
    #[must_use]
    pub const fn cqn(&self) -> Option<u32> {
        self.cq.cqn()
    }
    /// Free blocks.
    #[must_use]
    pub const fn free(&self) -> u32 {
        wq::free(self.size(), self.pc, self.cc)
    }
    /// Are sends outstanding?
    #[must_use]
    pub const fn has_pending(&self) -> bool {
        self.pc != self.cc
    }
    /// The ring's pages (CREATE_SQ `pas`).
    #[must_use]
    pub fn pas(&self) -> Pas {
        Pas::covering(self.sq.bus_addr(), SEND_WQE_BB << self.log_size)
    }
    /// The doorbell record's bus address.
    #[must_use]
    pub fn dbr(&self) -> hw::BusAddr {
        self.sq.bus_addr_at(SEND_WQE_BB << self.log_size)
    }
    /// Ring indices.
    #[must_use]
    pub const fn state(&self) -> TxState {
        TxState {
            pc: self.pc,
            cc: self.cc,
            rung: self.rung,
            cq_cc: self.cq.consumer_counter(),
            arm_sn: self.cq.arm_sn(),
        }
    }

    /// The device's names for this queue, once created.
    #[must_use]
    pub const fn ids(&self) -> Option<TxIds> {
        match (self.sqn, self.cq.cqn()) {
            (Some(sqn), Some(cqn)) => Some(TxIds {
                sqn,
                cqn,
                lkey: self.lkey,
                uar: self.uar,
            }),
            _ => None,
        }
    }

    fn write_seg(&mut self, at: usize, seg: &[u8; 16]) {
        self.sq.write_bytes(at, seg);
    }

    fn slot_off(&self, ctr: u16) -> usize {
        (wq::slot(ctr, self.size()) as usize) << SEND_WQE_SHIFT
    }

    /// Write a send of `segs` (`mlx5e_sq_xmit_wqe()`), padding the end of
    /// the ring with NOPs first if it would wrap. Does not ring the
    /// doorbell.
    #[inline]
    pub fn post(&mut self, segs: &[Segment], flags: TxFlags) -> Result<TxHandle, TxError> {
        let n = segs.len() as u32;
        if n == 0 || n > MAX_DATA_SEGS {
            return Err(TxError::Segments);
        }
        let eth = EthSeg {
            cs_flags: csum_flags(flags),
            ..EthSeg::default()
        };
        self.write_wqe(OPCODE_SEND, eth, &[], 0, segs)
    }

    /// Write an LSO send (`mlx5e_sq_xmit_wqe()` for a GSO packet with
    /// `MLX5_OPCODE_LSO`): the device cuts `payload` into `mss`-byte
    /// segments and puts a copy of `headers` (Ethernet, IP and TCP,
    /// inlined into the WQE: the one place this driver copies frame bytes)
    /// in front of each, fixing lengths, sequence numbers and checksums.
    /// The IP and TCP checksums are offloaded. Does not ring the doorbell.
    #[inline]
    pub fn post_lso(
        &mut self,
        headers: &[u8],
        payload: &[Segment],
        mss: u16,
    ) -> Result<TxHandle, TxError> {
        let n = payload.len() as u32;
        if n == 0 {
            return Err(TxError::Segments);
        }
        let Some((inl, _)) = lso_ds(headers.len() as u32, n) else {
            return Err(
                if headers.len() as u32 > MAX_INLINE_HEADER
                    || (headers.len() as u32) < INL_HDR_START_SZ
                {
                    TxError::Lso
                } else {
                    TxError::Segments
                },
            );
        };
        let bytes = payload
            .iter()
            .fold(headers.len() as u64, |a, s| a + u64::from(s.len));
        if mss == 0 || self.max_lso == 0 || bytes > u64::from(self.max_lso) {
            return Err(TxError::Lso);
        }
        let eth = EthSeg {
            cs_flags: ETH_WQE_L3_CSUM | ETH_WQE_L4_CSUM,
            mss,
            inline_sz: headers.len() as u16,
            inline_start: [headers[0], headers[1]],
        };
        self.write_wqe(
            OPCODE_LSO,
            eth,
            &headers[INL_HDR_START_SZ as usize..],
            inl,
            payload,
        )
    }

    /// The WQE: control segment, `eth`, `inline` (the header past its
    /// first two bytes) in `inl` units, one data segment per buffer.
    #[inline]
    fn write_wqe(
        &mut self,
        opcode: u8,
        eth: EthSeg,
        inline: &[u8],
        inl: u32,
        segs: &[Segment],
    ) -> Result<TxHandle, TxError> {
        let Some(sqn) = self.sqn else {
            return Err(TxError::NotCreated);
        };
        let ds = HEADER_DS + inl + segs.len() as u32;
        let wqebbs = wqebbs_for(ds);
        if wqebbs > self.size() {
            return Err(TxError::Segments);
        }
        let pad = wq::nops_before(self.size(), self.pc, wqebbs);
        if self.free() < pad + wqebbs {
            return Err(TxError::Full);
        }
        for _ in 0..pad {
            // mlx5e_post_nop(): one block, ds = 1
            let nop = CtrlSeg {
                opcode: OPCODE_NOP,
                wqe_index: self.pc,
                sqn,
                ds: 1,
                fm_ce_se: 0,
            };
            let at = self.slot_off(self.pc);
            self.write_seg(at, &nop.encode());
            self.pc = self.pc.wrapping_add(1);
        }
        let at = self.slot_off(self.pc);
        let ctrl = CtrlSeg {
            opcode,
            wqe_index: self.pc,
            sqn,
            ds: ds as u8,
            fm_ce_se: 0,
        };
        self.write_seg(at, &ctrl.encode());
        self.write_seg(at + 16, &eth.encode());
        if inl > 0 {
            let room = inl as usize * SEND_WQE_DS;
            self.sq.write_bytes(at + 32, inline);
            self.sq.zero(at + 32 + inline.len(), room - inline.len());
        }
        let at = at + inl as usize * SEND_WQE_DS;
        for (i, s) in segs.iter().enumerate() {
            let d = DataSeg {
                byte_count: s.len,
                lkey: self.lkey,
                addr: s.addr.0,
            };
            self.write_seg(at + 32 + 16 * i, &d.encode());
        }
        let h = TxHandle {
            counter: self.pc,
            wqebbs: wqebbs as u8,
        };
        self.last = Some(self.pc);
        self.pc = self.pc.wrapping_add(wqebbs as u16);
        Ok(h)
    }

    /// Publish what [`post`](Self::post) wrote (`mlx5e_notify_hw()`).
    #[inline]
    pub fn ring<B: Barrier + ?Sized>(&mut self, b: &B) {
        let Some(last) = self.last.take() else {
            return;
        };
        let lo = self.slot_off(last);
        let ce = self.sq.read_u8(lo + CTRL_FM_CE_SE) | CTRL_CQ_UPDATE;
        self.sq.write_u8(lo + CTRL_FM_CE_SE, ce);
        // Make the blocks since the last doorbell visible: one range, or
        // two when they wrap.
        let from = self.slot_off(self.rung);
        let blocks = wq::in_flight(self.pc, self.rung) as usize;
        let ring = SEND_WQE_BB << self.log_size;
        let first = blocks.min((ring - from) >> SEND_WQE_SHIFT);
        self.sq.sync_for_device(from, first << SEND_WQE_SHIFT);
        if blocks > first {
            self.sq
                .sync_for_device(0, (blocks - first) << SEND_WQE_SHIFT);
        }
        // "ensure wqe is visible to device before updating doorbell record"
        b.fence(Fence::DmaWrite);
        let dbr = ring + SND_DBR;
        self.sq.write_u32_le(dbr, u32::from(self.pc).to_be());
        self.sq.sync_for_device(dbr, 4);
        // "ensure doorbell record is visible to device before ringing the doorbell"
        b.fence(Fence::DmaWrite);
        let mut c = [0u8; 8];
        self.sq.read_bytes(lo, &mut c);
        let w0 = u32::from_be_bytes([c[0], c[1], c[2], c[3]]);
        let w1 = u32::from_be_bytes([c[4], c[5], c[6], c[7]]);
        let page = self.uar as usize;
        if page < UAR_PAGES {
            self.regs
                .write(BF.at(page, ADAPTER_PAGE_SIZE), be_pair(w0, w1));
        }
        self.rung = self.pc;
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

    /// The next completion (`mlx5e_poll_tx_cq()`): every WQE up to the
    /// CQE's `wqe_counter` is done, NOP padding included, and its blocks
    /// are free again. A counter the queue never posted is a device
    /// fault (`Err`); the entry is consumed either way.
    #[inline]
    pub fn reap<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
    ) -> Option<Result<TxDone, crate::error::Fault>> {
        let cqe = self.cq.poll(b)?;
        let ctr = cqe.wqe_counter;
        if !wq::outstanding(self.pc, self.cc, ctr) {
            return Some(Err(crate::error::Fault::WqeCounter { counter: ctr }));
        }
        // The WQE's size is in its own control segment (`ds`): read it
        // back, as Linux reads `wi->num_wqebbs` it stored beside it.
        let at = self.slot_off(ctr) + 4;
        self.sq.sync_for_cpu(at, 4);
        let ds = self.sq.read_u32_le(at).swap_bytes() & CTRL_DS_MASK;
        self.cc = ctr.wrapping_add(wqebbs_for(ds).max(1) as u16);
        Some(Ok(if cqe.opcode == opcode::REQ_ERR {
            TxDone::Error {
                counter: ctr,
                syndrome: cqe.syndrome,
                vendor: cqe.vendor_syndrome,
            }
        } else {
            TxDone::Sent { counter: ctr }
        }))
    }

    /// After reaping: hand the CQ entries back and ask for the next event
    /// (`mlx5_cqwq_update_db_record()`, then `mlx5e_cq_arm()`).
    #[inline]
    pub fn rearm<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.cq.update_ci();
        self.cq.arm(b, &self.regs, self.uar);
    }

    /// A completion event arrived for this queue's CQ.
    #[inline]
    pub fn note_event(&mut self) {
        self.cq.note_event();
    }

    /// Forget every outstanding send (after the SQ was flushed, moved
    /// back to RST, or destroyed): indices and doorbell record zero.
    pub fn reset(&mut self) {
        self.pc = 0;
        self.cc = 0;
        self.rung = 0;
        self.last = None;
        self.zero_dbr();
    }

    /// Give back the SQ and CQ memory.
    pub fn into_buffers(self) -> (D, D) {
        (self.sq, self.cq.into_buffer())
    }

    /// The CQ, for whatever stands in for the device (a benchmark
    /// writing completions).
    pub fn cq_mut(&mut self) -> &mut Cq<D> {
        &mut self.cq
    }

    #[cfg(test)]
    pub(crate) fn sq_mut(&mut self) -> &mut D {
        &mut self.sq
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cqe::Cqe;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec;
    use std::vec::Vec;

    type Q<'a> = TxQueue<&'a ArrayMmio<0x1000>, HostDma<Vec<u8>>>;

    fn queue(regs: &ArrayMmio<0x1000>, log: u8) -> Q<'_> {
        let sq = HostDma::new(vec![0u8; Q::sq_bytes(log)], BusAddr(0x10_0000));
        let cq = HostDma::new(vec![0u8; Q::cq_bytes(log)], BusAddr(0x20_0000));
        let mut q = TxQueue::new(sq, cq, regs, log).unwrap();
        q.sqn = Some(0x77);
        q.lkey = 0x100;
        q.uar = 1;
        q
    }

    #[test]
    fn a_send_is_ctrl_eth_data_and_the_doorbell_is_its_first_8_bytes() {
        let regs = ArrayMmio::<0x1000>::new();
        let mut q = queue(&regs, 3);
        let hal = NopHal::new();
        let h = q
            .transmit(
                &hal,
                &[Segment::new(BusAddr(0xabc0), 60)],
                TxFlags { csum: true },
            )
            .unwrap();
        assert_eq!(
            h,
            TxHandle {
                counter: 0,
                wqebbs: 1
            }
        );
        let b = q.sq_mut().bytes().to_vec();
        assert_eq!(&b[0..8], &[0, 0, 0, 0x0a, 0, 0, 0x77, 3]);
        assert_eq!(b[11], CTRL_CQ_UPDATE);
        assert_eq!(b[16 + 4], 0xc0);
        assert_eq!(&b[32..36], &60u32.to_be_bytes());
        assert_eq!(&b[36..40], &0x100u32.to_be_bytes());
        // doorbell record (send half) = pc
        assert_eq!(&b[512 + 4..512 + 8], &1u32.to_be_bytes());
        let bf = u64::from(regs.read32(0x1800)) | (u64::from(regs.read32(0x1804)) << 32);
        assert_eq!(bf.to_le_bytes(), [0, 0, 0, 0x0a, 0, 0, 0x77, 3]);
    }

    #[test]
    fn the_ring_end_is_padded_with_nops() {
        let regs = ArrayMmio::<0x1000>::new();
        let mut q = queue(&regs, 3);
        let hal = NopHal::new();
        for _ in 0..7 {
            q.post(&[Segment::new(BusAddr(0x1000), 64)], TxFlags::default())
                .unwrap();
        }
        // pc = 7: a three-buffer send (2 blocks) needs one NOP first, and
        // the ring only has one free slot left.
        let segs = [Segment::new(BusAddr(0x1000), 64); 3];
        assert_eq!(q.post(&segs, TxFlags::default()), Err(TxError::Full));
        q.ring(&hal);
        // the device completes the first six
        let cqe = Cqe {
            opcode: opcode::REQ,
            wqe_counter: 5,
            ..Cqe::default()
        };
        q.cq.buffer_mut().write_bytes(0, &cqe.encode(0));
        assert_eq!(q.reap(&hal), Some(Ok(TxDone::Sent { counter: 5 })));
        assert_eq!(q.free(), 7);
        let h = q.post(&segs, TxFlags::default()).unwrap();
        assert_eq!(
            h,
            TxHandle {
                counter: 8,
                wqebbs: 2
            }
        );
        let b = q.sq_mut().bytes();
        assert_eq!(b[7 * 64 + 3], OPCODE_NOP);
        assert_eq!(b[7 * 64 + 7], 1);
    }

    #[test]
    fn an_lso_send_inlines_its_header_before_the_data() {
        let regs = ArrayMmio::<0x1000>::new();
        let mut q = queue(&regs, 3);
        let hdr: Vec<u8> = (0..54u8).collect();
        let seg = Segment::new(BusAddr(0x4000), 3000);
        // no LSO capability: refused
        assert_eq!(q.post_lso(&hdr, &[seg], 1448), Err(TxError::Lso));
        q.max_lso = 1 << 16;
        let h = q.post_lso(&hdr, &[seg], 1448).unwrap();
        assert_eq!(h.wqebbs, 2);
        let b = q.sq_mut().bytes().to_vec();
        // opcode LSO, ds = 2 + 4 + 1
        assert_eq!((b[3], b[7]), (OPCODE_LSO, 7));
        assert_eq!(&b[16 + 6..16 + 8], &1448u16.to_be_bytes());
        assert_eq!(&b[16 + 12..16 + 16], &[0, 54, 0, 1]);
        assert_eq!(&b[32..32 + 52], &hdr[2..]);
        assert_eq!(&b[32 + 52..32 + 64], &[0; 12]);
        // the data segment after the inline units
        assert_eq!(&b[96..100], &3000u32.to_be_bytes());
        assert_eq!(&b[104..112], &0x4000u64.to_be_bytes());
    }

    #[test]
    fn a_counter_never_posted_is_a_fault() {
        let regs = ArrayMmio::<0x1000>::new();
        let mut q = queue(&regs, 3);
        let hal = NopHal::new();
        q.transmit(
            &hal,
            &[Segment::new(BusAddr(0x1000), 64)],
            TxFlags::default(),
        )
        .unwrap();
        let cqe = Cqe {
            opcode: opcode::REQ,
            wqe_counter: 4,
            ..Cqe::default()
        };
        q.cq.buffer_mut().write_bytes(0, &cqe.encode(0));
        assert!(matches!(q.reap(&hal), Some(Err(_))));
    }
}
