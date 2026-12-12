//! The receive data path: one cyclic receive queue and its completion
//! queue (Linux `en_rx.c` `mlx5e_alloc_rx_wqe()`, `mlx5e_post_rx_wqes()`,
//! `mlx5e_handle_rx_cqe()`, `mlx5e_poll_rx_cq()`; `wq.h`
//! `mlx5_wq_cyc_update_db_record()`).
//!
//! Each receive WQE is one data segment naming one caller buffer. The
//! RQ has no MMIO doorbell: [`RxQueue::ring`] writes the producer counter
//! to the doorbell record after a [`Fence::DmaWrite`] (`dma_wmb()`), and
//! the device reads it when a packet arrives. Completions name the WQE by
//! counter; the caller maps the slot back to its buffer.

use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

use crate::cq::{Cq, DBR_BYTES};
use crate::error::Invalid;
use crate::regs::ADAPTER_PAGE_SIZE;
use crate::wire::commands::Pas;
use crate::wire::cqe::{checks, opcode};
use crate::wire::wqe::{DataSeg, RECV_WQE_SHIFT, RECV_WQE_SIZE};
use crate::wq::{self, MAX_LOG_SIZE};

/// One received packet, or a receive error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rx {
    /// Ring slot of the buffer it landed in (what [`RxQueue::post`] returned).
    pub slot: u16,
    /// Bytes written (`byte_cnt`).
    pub len: u32,
    /// L3 and L4 checksums verified (`CQE_L3_OK | CQE_L4_OK`, Linux's
    /// `CHECKSUM_UNNECESSARY` condition).
    pub csum_ok: bool,
    /// `rss_hash_result`.
    pub rss_hash: u32,
    /// The stripped VLAN tag (`cqe_has_vlan()`).
    pub vlan: Option<u16>,
    /// `MLX5_CQE_RESP_ERR`: the syndrome, and the buffer holds nothing.
    pub error: Option<u8>,
}

/// Ring indices of an [`RxQueue`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxState {
    /// Producer counter.
    pub pc: u16,
    /// Consumer counter.
    pub cc: u16,
    /// CQ consumer counter.
    pub cq_cc: u32,
    /// CQ arm sequence number.
    pub arm_sn: u32,
}

/// What the device named an [`RxQueue`]'s objects, and the UAR and
/// memory key it uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxIds {
    /// RQ number.
    pub rqn: u32,
    /// CQ number.
    pub cqn: u32,
    /// Data segments' `lkey`.
    pub lkey: u32,
    /// UAR page index.
    pub uar: u32,
}

/// A receive queue with its completion queue.
#[derive(Debug)]
pub struct RxQueue<M, D> {
    regs: M,
    rq: D,
    log_size: u8,
    pc: u16,
    cc: u16,
    pub(crate) cq: Cq<D>,
    pub(crate) rqn: Option<u32>,
    pub(crate) lkey: u32,
    pub(crate) uar: u32,
}

impl<M: Mmio, D: DmaBuffer> RxQueue<M, D> {
    /// Bytes the receive ring of `1 << log_size` entries needs.
    #[must_use]
    pub const fn rq_bytes(log_size: u8) -> usize {
        // the ring rounded up to a page (pas[] lists whole pages), then the record
        let ring = RECV_WQE_SIZE << log_size;
        ring.div_ceil(ADAPTER_PAGE_SIZE) * ADAPTER_PAGE_SIZE + DBR_BYTES
    }
    /// Bytes its CQ needs (`log_cq_size = log_rq_size`).
    #[must_use]
    pub const fn cq_bytes(log_size: u8) -> usize {
        Cq::<D>::bytes(log_size)
    }

    fn dbr_off(&self) -> usize {
        (RECV_WQE_SIZE << self.log_size).div_ceil(ADAPTER_PAGE_SIZE) * ADAPTER_PAGE_SIZE
    }

    /// A queue of `1 << log_size` entries over `rq` and `cq` (both 4 KiB
    /// aligned). Touches no register.
    pub fn new(rq: D, cq: D, regs: M, log_size: u8) -> Result<Self, Invalid> {
        let mut q = Self::attach(rq, Cq::new(cq, log_size)?, regs, log_size)?;
        q.reset();
        Ok(q)
    }

    /// A live queue rebuilt from its memory, the device's names
    /// ([`ids`](Self::ids)) and the indices [`state`](Self::state)
    /// reported. Indices no queue of this size can be in are refused.
    /// Touches no memory.
    pub fn from_parts(
        rq: D,
        cq: D,
        regs: M,
        log_size: u8,
        ids: RxIds,
        st: RxState,
    ) -> Result<Self, Invalid> {
        let cq = Cq::from_parts(cq, log_size, Some(ids.cqn), st.cq_cc, st.arm_sn)?;
        let mut q = Self::attach(rq, cq, regs, log_size)?;
        if wq::in_flight(st.pc, st.cc) > q.size() {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: log_size,
            });
        }
        q.pc = st.pc;
        q.cc = st.cc;
        q.rqn = Some(ids.rqn);
        q.lkey = ids.lkey;
        q.uar = ids.uar;
        Ok(q)
    }

    fn attach(rq: D, cq: Cq<D>, regs: M, log_size: u8) -> Result<Self, Invalid> {
        if log_size == 0 || log_size > MAX_LOG_SIZE {
            return Err(Invalid::QueueSize {
                log: log_size,
                max: MAX_LOG_SIZE,
            });
        }
        let need = Self::rq_bytes(log_size);
        if rq.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: rq.len(),
            });
        }
        if !rq.bus_addr().is_aligned(ADAPTER_PAGE_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: ADAPTER_PAGE_SIZE as u64,
            });
        }
        Ok(Self {
            regs,
            rq,
            log_size,
            pc: 0,
            cc: 0,
            cq,
            rqn: None,
            lkey: 0,
            uar: 0,
        })
    }

    /// The device's names for this queue, once created.
    #[must_use]
    pub const fn ids(&self) -> Option<RxIds> {
        match (self.rqn, self.cq.cqn()) {
            (Some(rqn), Some(cqn)) => Some(RxIds {
                rqn,
                cqn,
                lkey: self.lkey,
                uar: self.uar,
            }),
            _ => None,
        }
    }

    /// `log2` of the ring size.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.log_size
    }
    const fn size(&self) -> u32 {
        1 << self.log_size
    }
    /// The RQ number, once created.
    #[must_use]
    pub const fn rqn(&self) -> Option<u32> {
        self.rqn
    }
    /// The CQ number, once created.
    #[must_use]
    pub const fn cqn(&self) -> Option<u32> {
        self.cq.cqn()
    }
    /// Slots without a posted buffer (`mlx5_wq_cyc_missing()`).
    #[must_use]
    pub const fn missing(&self) -> u32 {
        wq::free(self.size(), self.pc, self.cc)
    }
    /// The ring's pages.
    #[must_use]
    pub fn pas(&self) -> Pas {
        Pas::covering(self.rq.bus_addr(), RECV_WQE_SIZE << self.log_size)
    }
    /// The doorbell record's bus address.
    #[must_use]
    pub fn dbr(&self) -> hw::BusAddr {
        self.rq.bus_addr_at(self.dbr_off())
    }
    /// Ring indices.
    #[must_use]
    pub const fn state(&self) -> RxState {
        RxState {
            pc: self.pc,
            cc: self.cc,
            cq_cc: self.cq.consumer_counter(),
            arm_sn: self.cq.arm_sn(),
        }
    }

    /// Post `buf` for a packet (`mlx5e_alloc_rx_wqe()`); returns its slot,
    /// or `None` when every slot holds a buffer.
    #[inline]
    pub fn post(&mut self, buf: Segment) -> Option<u16> {
        if self.missing() == 0 {
            return None;
        }
        let slot = wq::slot(self.pc, self.size()) as u16;
        let d = DataSeg {
            byte_count: buf.len,
            lkey: self.lkey,
            addr: buf.addr.0,
        };
        let at = (slot as usize) << RECV_WQE_SHIFT;
        self.rq.write_bytes(at, &d.encode());
        self.rq.sync_for_device(at, RECV_WQE_SIZE);
        self.pc = self.pc.wrapping_add(1);
        Some(slot)
    }

    /// Publish the posted buffers: [`Fence::DmaWrite`] ("ensure wqes are
    /// visible to device before updating doorbell record", `dma_wmb()`),
    /// then the producer counter into the doorbell record.
    #[inline]
    pub fn ring<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaWrite);
        let at = self.dbr_off();
        self.rq.write_u32_le(at, u32::from(self.pc).to_be());
        self.rq.sync_for_device(at, 4);
    }

    /// The next received packet (`mlx5e_handle_rx_cqe()`), or `None`.
    /// A completion for a slot the queue does not hold a buffer in is a
    /// device fault; the entry is consumed either way.
    #[inline]
    pub fn receive<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
    ) -> Option<Result<Rx, crate::error::Fault>> {
        let cqe = self.cq.poll(b)?;
        let ctr = cqe.wqe_counter;
        if !wq::outstanding(self.pc, self.cc, ctr) {
            return Some(Err(crate::error::Fault::WqeCounter { counter: ctr }));
        }
        // mlx5_wq_cyc_pop(): the cyclic RQ completes in order.
        self.cc = self.cc.wrapping_add(1);
        let error = (cqe.opcode == opcode::RESP_ERR || cqe.opcode == opcode::REQ_ERR)
            .then_some(cqe.syndrome);
        let ok = checks::L3_OK | checks::L4_OK;
        Some(Ok(Rx {
            slot: wq::slot(ctr, self.size()) as u16,
            len: cqe.byte_cnt,
            csum_ok: cqe.checks & ok == ok,
            rss_hash: cqe.rss_hash,
            vlan: cqe.has_vlan().then_some(cqe.vlan_info),
            error,
        }))
    }

    /// After receiving: hand the CQ entries back and ask for the next
    /// event (`mlx5_cqwq_update_db_record()`, `mlx5e_cq_arm()`).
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

    /// Forget every posted buffer (`mlx5e_rqwq_reset()`): indices and
    /// doorbell record zero. The caller still owns the buffers it posted.
    pub fn reset(&mut self) {
        self.pc = 0;
        self.cc = 0;
        let at = self.dbr_off();
        self.rq.zero(at, 8);
        self.rq.sync_for_device(at, 8);
    }

    /// The CQ, for whatever stands in for the device (a benchmark
    /// writing completions).
    pub fn cq_mut(&mut self) -> &mut Cq<D> {
        &mut self.cq
    }

    /// Give back the RQ and CQ memory.
    pub fn into_buffers(self) -> (D, D) {
        (self.rq, self.cq.into_buffer())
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

    #[test]
    fn post_ring_and_receive() {
        type Q<'a> = RxQueue<&'a ArrayMmio<0x1000>, HostDma<Vec<u8>>>;
        let regs = ArrayMmio::<0x1000>::new();
        let rq = HostDma::new(vec![0u8; Q::rq_bytes(2)], BusAddr(0x10_0000));
        let cq = HostDma::new(vec![0u8; Q::cq_bytes(2)], BusAddr(0x20_0000));
        let mut q: Q<'_> = RxQueue::new(rq, cq, &regs, 2).unwrap();
        q.lkey = 7;
        let hal = NopHal::new();
        for i in 0..4 {
            assert_eq!(
                q.post(Segment::new(BusAddr(0x1000 * (i + 1)), 2048)),
                Some(i as u16)
            );
        }
        assert_eq!(q.post(Segment::new(BusAddr(0), 1)), None);
        q.ring(&hal);
        assert_eq!(&q.rq.bytes()[4096..4100], &4u32.to_be_bytes());
        assert_eq!(&q.rq.bytes()[16 + 4..16 + 8], &7u32.to_be_bytes());
        let cqe = Cqe {
            opcode: opcode::RESP_SEND,
            wqe_counter: 0,
            byte_cnt: 60,
            checks: checks::L2_OK | checks::L3_OK | checks::L4_OK,
            ..Cqe::default()
        };
        q.cq.buffer_mut().write_bytes(0, &cqe.encode(0));
        let rx = q.receive(&hal).unwrap().unwrap();
        assert_eq!((rx.slot, rx.len, rx.csum_ok, rx.error), (0, 60, true, None));
        assert_eq!(q.missing(), 1);
    }
}
