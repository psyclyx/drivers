//! Shared scaffolding: a simulated world with the ConnectX model, the
//! bring-up the tests share, and one Ethernet queue pair.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use core::time::Duration;

use hw::pci::vendor::MELLANOX;
use hw::time::{ms, us};
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment};
use mlx5::cmdq::{MIN_BLOCKS_PER_SLOT, mailbox_bytes};
use mlx5::ctrl::{Config, Controller, EthResources, Timeouts};
use mlx5::eq::Eq;
use mlx5::rx::RxQueue;
use mlx5::steering::{RxSteering, TtcDests};
use mlx5::tx::TxQueue;
use mlx5_model::{Mlx5Model, ModelConfig, RegionPool};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Mlx5Model>;
pub type M = SimMmio<Mlx5Model>;
pub type D = SimDma<Mlx5Model>;
pub type Ctrl = Controller<M, D, RegionPool>;

/// Pages in the firmware page pool.
pub const POOL_PAGES: usize = 256;
/// `log2` of the queue sizes the tests use.
pub const LOG_Q: u8 = 4;
/// Receive buffer size.
pub const BUF: usize = 2048;
/// The netdev MTU the tests run with.
pub const MTU: u16 = 1500;

/// The model's MAC address (its NIC vport's permanent address).
pub fn mac() -> eth::addr::MacAddr {
    eth::addr::MacAddr(ModelConfig::default().mac)
}

/// Linux's configuration for a ConnectX-5.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(PciId::new(MELLANOX, 0x1017))).expect("ConnectX-5 binds")
}

/// [`config`] with bounds short enough for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            fw_pre_init: Bound::new(ms(100), ms(1)),
            fw_init: Bound::new(ms(100), ms(1)),
            cmd: Bound::new(ms(50), us(10)),
            reclaim: Bound::new(ms(20), ms(1)),
            pci_toggle: Bound::new(ms(200), ms(5)),
            fw_reset: Bound::new(ms(200), ms(10)),
            ..Timeouts::LINUX
        },
        ..config()
    }
}

/// A pool of [`POOL_PAGES`] pages in simulated memory.
pub fn pool(sim: &S, pages: usize) -> RegionPool {
    let region = sim.alloc(pages * 4096, 4096);
    RegionPool::new(region.bus_addr(), pages)
}

pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(Mlx5Model::new(cfg), DMA_BASE);
    let ctrl = attach(&sim, config, POOL_PAGES).expect("attach");
    (sim, ctrl)
}

pub fn attach(sim: &S, config: Config, pages: usize) -> Result<Ctrl, mlx5::Error> {
    let page = sim.alloc(4096, 4096);
    let mbox = sim.alloc(mailbox_bytes(MIN_BLOCKS_PER_SLOT), 1024);
    Controller::new(sim.mmio(), page, mbox, pool(sim, pages), config)
}

/// The async EQ's size here (Linux sizes it for `MLX5_NUM_ASYNC_EQE`).
pub const LOG_ASYNC_EQ: u8 = 6;

/// enable, open, a UAR and the async EQ on vector 0.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) {
    sim.run(ctrl.enable(sim)).expect("enable");
    sim.run(ctrl.open(sim)).expect("open");
    sim.run(ctrl.alloc_uar(sim)).expect("uar");
    let eq = Eq::new(
        sim.alloc(Eq::<M, D>::bytes(LOG_ASYNC_EQ), 4096),
        ctrl.mmio_handle(),
        LOG_ASYNC_EQ,
    )
    .expect("async eq");
    ctrl.attach_async_eq(eq);
    sim.run(ctrl.start_async_events(sim, 0))
        .expect("async events");
}

/// One Ethernet queue pair on a completion EQ on vector 1.
pub struct Eth {
    pub eq: Eq<M, D>,
    pub eqn: u8,
    pub res: EthResources,
    pub tx: TxQueue<M, D>,
    pub rx: RxQueue<M, D>,
    pub tir: u32,
    pub steer: RxSteering,
    pub bufs: Vec<D>,
}

pub fn open_eth(sim: &S, ctrl: &mut Ctrl) -> Eth {
    let mut eq = Eq::new(sim.alloc(Eq::<M, D>::bytes(6), 4096), ctrl.mmio_handle(), 6).unwrap();
    let eqn = sim.run(ctrl.create_eq(sim, &mut eq, 1)).expect("comp eq");
    let res = sim.run(ctrl.create_eth_resources(sim)).expect("resources");
    let mut tx = TxQueue::new(
        sim.alloc(TxQueue::<M, D>::sq_bytes(LOG_Q), 4096),
        sim.alloc(TxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
        ctrl.mmio_handle(),
        LOG_Q,
    )
    .unwrap();
    sim.run(ctrl.create_tx_queue(sim, &mut tx, &res, eqn))
        .expect("tx queue");
    let mut rx = RxQueue::new(
        sim.alloc(RxQueue::<M, D>::rq_bytes(LOG_Q), 4096),
        sim.alloc(RxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
        ctrl.mmio_handle(),
        LOG_Q,
    )
    .unwrap();
    sim.run(ctrl.create_rx_queue(sim, &mut rx, &res, eqn))
        .expect("rx queue");
    let tir = sim.run(ctrl.create_tir(sim, &rx, &res)).expect("tir");
    let steer = sim
        .run(ctrl.create_rx_steering(sim, mac(), &TtcDests::direct(tir)))
        .expect("steering");
    assert_eq!(sim.run(ctrl.start_port(sim, MTU)).expect("port"), MTU);
    let bufs = (0..1usize << LOG_Q).map(|_| sim.alloc(BUF, 64)).collect();
    Eth {
        eq,
        eqn,
        res,
        tx,
        rx,
        tir,
        steer,
        bufs,
    }
}

impl Eth {
    /// Post every receive buffer and publish them.
    pub fn fill_rx(&mut self, sim: &S) {
        while self.rx.missing() > 0 {
            let slot = (self.rx.state().pc as usize) & ((1 << LOG_Q) - 1);
            let b = &self.bufs[slot];
            self.rx
                .post(Segment::new(b.bus_addr(), BUF as u32))
                .expect("free slot");
        }
        self.rx.ring(sim);
    }

    /// Tear the pair down.
    pub fn close(mut self, sim: &S, ctrl: &mut Ctrl) {
        sim.run(ctrl.stop_port(sim)).expect("port");
        sim.run(ctrl.destroy_rx_steering(sim, self.steer))
            .expect("steering");
        sim.run(ctrl.destroy_tir(sim, self.tir)).expect("tir");
        sim.run(ctrl.destroy_rx_queue(sim, &mut self.rx))
            .expect("rx");
        sim.run(ctrl.destroy_tx_queue(sim, &mut self.tx))
            .expect("tx");
        sim.run(ctrl.destroy_eth_resources(sim, self.res))
            .expect("resources");
        sim.run(ctrl.destroy_eq(sim, &mut self.eq)).expect("eq");
    }
}

/// A frame of `len` bytes (at least 6) to the model's address, every
/// later byte a function of its index and `seed`.
pub fn frame(len: usize, seed: u8) -> Vec<u8> {
    let m = mac().0;
    (0..len)
        .map(|i| {
            m.get(i)
                .copied()
                .unwrap_or((i as u8).wrapping_mul(7) ^ seed)
        })
        .collect()
}

/// Copy `data` into a fresh buffer and return it with its segment.
pub fn tx_buf(sim: &S, data: &[u8]) -> (D, Segment) {
    let mut b = sim.alloc(data.len().max(1), 64);
    b.write_bytes(0, data);
    b.sync_for_device(0, data.len());
    let s = Segment::new(b.bus_addr(), data.len() as u32);
    (b, s)
}

/// Let the model run for `d`.
pub fn settle(sim: &S, d: Duration) {
    sim.advance(d);
    sim.tick();
}
