//! Shared scaffolding: a simulated world with the NetXtreme model, the
//! bring-up the tests share, and one Ethernet queue pair.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use core::time::Duration;

use bnxt::ctrl::L2Filter;
use bnxt::ctrl::{Config, Controller, Resources, RingCfg, Timeouts, Vnic};
use bnxt::hwrm::DMA_BYTES;
use bnxt::quirks::BROADCOM;
use bnxt::wire::cmd::{INVALID_STAT_CTX, rx_mask};
use bnxt::{Nq, RxQueue, TxQueue};
use bnxt_model::{BAR1, BnxtModel, ModelConfig};
use hw::time::{ms, us};
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment, Window};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<BnxtModel>;
pub type M = SimMmio<BnxtModel>;
pub type B1 = Window<SimMmio<BnxtModel>>;
pub type D = SimDma<BnxtModel>;
pub type Ctrl = Controller<M, D>;

/// `log2` of the BD rings the tests use.
pub const LOG_Q: u8 = 5;
/// `log2` of their completion rings.
pub const LOG_CQ: u8 = 7;
/// RX buffer size.
pub const BUF: usize = 2048;
/// Aggregation buffer size.
pub const AGG_BUF: usize = 4096;
/// The handles the queues' completion rings report on the NQ
/// (`BNXT_SET_NQ_HDL()`: type in the top byte).
pub const RX_HANDLE: u64 = 0x0000_0000;
pub const TX_HANDLE: u64 = 0x0100_0000;

/// Context memory the tests give every controller: enough for the
/// model's backing store with RoCE (66 pages).
pub const CTX_BYTES: usize = 96 * 4096;

/// Chip numbers of each generation.
pub const P3: u16 = 0x16c8;
pub const P4: u16 = 0x16d7;
pub const P5: u16 = 0x1750;
pub const P7: u16 = 0x1760;

/// Linux's configuration for a BCM57508.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(PciId::new(BROADCOM, 0x1750))).expect("BCM57508 binds")
}

/// [`config`] with bounds short enough for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            hwrm: Bound::new(ms(5), us(5)),
            valid_bit: Bound::new(ms(2), us(5)),
            fatal_check: us(500),
            flr_settle: ms(1),
            fw_poll: ms(20),
            ..Timeouts::LINUX
        },
        ..config()
    }
}

/// The model of a chip of `chip_num`, otherwise default.
pub fn chip(chip_num: u16) -> ModelConfig {
    ModelConfig {
        chip_num,
        ..ModelConfig::default()
    }
}

pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(BnxtModel::new(cfg), DMA_BASE);
    let mut ctrl = Controller::new(sim.mmio(), sim.alloc(DMA_BYTES, 4096), config).expect("attach");
    ctrl.set_context_memory(sim.alloc(CTX_BYTES, 4096))
        .expect("context memory");
    (sim, ctrl)
}

/// BAR1 of the simulated device.
pub fn bar1(sim: &S) -> B1 {
    Window::new(sim.mmio(), BAR1)
}

/// enable.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) {
    sim.run(ctrl.enable(sim)).expect("enable");
}

/// One queue pair with its notification queues, a VNIC and the MAC filter.
pub struct Eth {
    pub ev: Nq<B1, D>,
    pub nq: Option<Nq<B1, D>>,
    pub stat: u32,
    pub stats: D,
    pub tx: TxQueue<B1, D>,
    pub rx: RxQueue<B1, D>,
    pub vnic: Vnic,
    pub filter: L2Filter,
    pub bufs: Vec<D>,
    pub agg_bufs: Vec<D>,
}

/// Reserve, allocate the event ring (vector 0), the NQ (P5+, vector 1),
/// a statistics context, a TX queue and an RX queue (with an aggregation
/// ring when `agg`), a VNIC with the MAC filter and broadcast, and arm
/// everything.
pub fn open_eth(sim: &S, ctrl: &mut Ctrl, agg: bool) -> Eth {
    let p5 = ctrl.detected().generation.is_p5_plus();
    sim.run(ctrl.reserve(
        sim,
        Resources {
            tx: 1,
            rx: 1 + u16::from(agg),
            cp: if p5 { 2 } else { 3 },
            nq: 2,
            stat: 1,
            vnic: 1,
            rss_ctx: 1,
            grp: 1,
        },
    ))
    .expect("reserve");
    let mut ev = Nq::new(sim.alloc(Nq::<B1, D>::bytes(6), 4096), bar1(sim), 6).unwrap();
    sim.run(ctrl.alloc_nq(sim, &mut ev, 0)).expect("event ring");
    sim.run(ctrl.set_async_event_ring(sim, &ev))
        .expect("async event ring");
    let mut nq = None;
    let mut nqid = None;
    if p5 {
        let mut q = Nq::new(sim.alloc(Nq::<B1, D>::bytes(8), 4096), bar1(sim), 8).unwrap();
        nqid = Some(sim.run(ctrl.alloc_nq(sim, &mut q, 1)).expect("nq"));
        nq = Some(q);
    }
    let stats = sim.alloc(512, 64);
    let stat = sim
        .run(ctrl.alloc_stat_ctx(sim, stats.bus_addr(), 512))
        .expect("stat ctx");
    let mut tx = TxQueue::new(
        sim.alloc(TxQueue::<B1, D>::ring_bytes(LOG_Q), 4096),
        sim.alloc(TxQueue::<B1, D>::cq_bytes(LOG_Q), 4096),
        bar1(sim),
        LOG_Q,
        LOG_Q,
    )
    .unwrap();
    sim.run(ctrl.alloc_tx(
        sim,
        &mut tx,
        RingCfg {
            logical_id: 1,
            agg_logical_id: 0,
            nq: nqid,
            handle: TX_HANDLE,
            stat_ctx: stat,
        },
    ))
    .expect("tx");
    let mut rx = RxQueue::new(
        sim.alloc(RxQueue::<B1, D>::ring_bytes(LOG_Q), 4096),
        sim.alloc(RxQueue::<B1, D>::cq_bytes(LOG_CQ), 4096),
        bar1(sim),
        LOG_Q,
        LOG_CQ,
        BUF as u16,
    )
    .unwrap();
    if agg {
        rx = rx
            .with_agg(
                sim.alloc(RxQueue::<B1, D>::ring_bytes(LOG_Q), 4096),
                LOG_Q,
                AGG_BUF as u16,
            )
            .unwrap();
    }
    let bufs: Vec<D> = (0..1usize << LOG_Q).map(|_| sim.alloc(BUF, 64)).collect();
    let agg_bufs: Vec<D> = if agg {
        (0..1usize << LOG_Q)
            .map(|_| sim.alloc(AGG_BUF, 64))
            .collect()
    } else {
        Vec::new()
    };
    let mut eth_rx = rx;
    fill(&mut eth_rx, &bufs, &agg_bufs);
    sim.run(ctrl.alloc_rx(
        sim,
        &mut eth_rx,
        RingCfg {
            logical_id: 2,
            agg_logical_id: 3,
            nq: nqid,
            handle: RX_HANDLE,
            stat_ctx: if p5 { stat } else { INVALID_STAT_CTX },
        },
    ))
    .expect("rx");
    let vnic = sim.run(ctrl.alloc_vnic(sim, &eth_rx)).expect("vnic");
    let mac = ctrl.detected().mac();
    let filter = sim.run(ctrl.add_l2_filter(sim, vnic, mac)).expect("filter");
    sim.run(ctrl.set_rx_mask(sim, vnic, rx_mask::BCAST))
        .expect("rx mask");
    tx.rearm(sim);
    eth_rx.rearm(sim);
    if let Some(q) = nq.as_ref() {
        q.arm(sim);
    }
    ev.arm(sim);
    Eth {
        ev,
        nq,
        stat,
        stats,
        tx,
        rx: eth_rx,
        vnic,
        filter,
        bufs,
        agg_bufs,
    }
}

/// Post every free RX (and aggregation) slot with its buffer; no doorbell.
pub fn fill(rx: &mut RxQueue<B1, D>, bufs: &[D], agg: &[D]) {
    while rx.missing() > 0 {
        let s = usize::from(rx.next_slot());
        rx.post(Segment::new(bufs[s].bus_addr(), BUF as u32))
            .expect("free slot");
    }
    while rx.agg_missing() > 0 {
        let s = usize::from(rx.next_agg_slot().unwrap());
        rx.post_agg(Segment::new(agg[s].bus_addr(), AGG_BUF as u32))
            .expect("free agg slot");
    }
}

impl Eth {
    /// Re-post and publish.
    pub fn refill(&mut self, sim: &S) {
        fill(&mut self.rx, &self.bufs, &self.agg_bufs);
        self.rx.ring(sim);
    }

    /// Free everything in Linux's order.
    pub fn close(mut self, sim: &S, ctrl: &mut Ctrl) {
        sim.run(ctrl.free_l2_filter(sim, self.filter))
            .expect("filter");
        sim.run(ctrl.free_vnic(sim, self.vnic)).expect("vnic");
        sim.run(ctrl.free_rx(sim, &mut self.rx)).expect("rx");
        sim.run(ctrl.free_tx(sim, &mut self.tx)).expect("tx");
        sim.run(ctrl.free_stat_ctx(sim, self.stat)).expect("stat");
        if let Some(mut q) = self.nq.take() {
            sim.run(ctrl.free_nq(sim, &mut q)).expect("nq");
        }
        sim.run(ctrl.free_nq(sim, &mut self.ev))
            .expect("event ring");
    }
}

/// A frame to `dst` of `len` bytes, every payload byte a function of its
/// index and `seed`.
pub fn frame(dst: [u8; 6], len: usize, seed: u8) -> Vec<u8> {
    let mut f: Vec<u8> = (0..len).map(|i| (i as u8).wrapping_mul(7) ^ seed).collect();
    f[..6].copy_from_slice(&dst);
    f
}

/// Copy `data` into a fresh buffer and return it with its segment.
pub fn tx_buf(sim: &S, data: &[u8]) -> (D, Segment) {
    let mut b = sim.alloc(data.len().max(1), 64);
    b.write_bytes(0, data);
    b.sync_for_device(0, data.len());
    let s = Segment::new(b.bus_addr(), data.len() as u32);
    (b, s)
}

/// Read `len` bytes of `buf` back (as a stack would, after `sync_for_cpu`).
pub fn read_back(buf: &D, len: usize) -> Vec<u8> {
    buf.sync_for_cpu(0, len);
    let mut v = vec![0u8; len];
    buf.read_bytes(0, &mut v);
    v
}

/// Let the model run for `d`.
pub fn settle(sim: &S, d: Duration) {
    sim.advance(d);
    sim.tick();
}
