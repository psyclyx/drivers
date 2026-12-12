//! Shared scaffolding for the scenario tests: a simulated PF, the bring-up
//! sequence, rings and frames.
#![allow(
    dead_code,
    unreachable_pub,
    unused_imports,
    clippy::large_types_passed_by_value
)]

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Bound, PciKey};
use ice::cq::ControlQueue;
use ice::ctrl::{Config, Controller, LinkEvent, Timeouts};
use ice::regs::ADMINQ;
use ice::rx::{Rx, RxFrame, RxOptions, RxQueue};
use ice::tx::{Segment, TxFlags, TxHandle, TxQueue};
use ice_model::{IceModel, ModelConfig, pkg};
use libie::cq::Geometry;
use sim::{BusAddr, DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub type S = Sim<IceModel>;
pub type Mm = SimMmio<IceModel>;
pub type Dma = SimDma<IceModel>;
pub type Ice = Controller<Mm, Dma>;
pub type Tx = TxQueue<Mm, Dma>;
pub type RxQ = RxQueue<Mm, Dma>;

/// A small admin queue: 16 descriptors each way, a 4 KiB command buffer
/// (package buffers and capability lists need it), 512-byte events.
pub const GEO: Geometry = Geometry {
    sq_len: 16,
    rq_len: 16,
    sq_buf: 4096,
    rq_buf: 512,
    ..ice::cq::ADMIN
};
/// Descriptors per data ring (`ICE_MIN_NUM_DESC`).
pub const RING: u32 = 64;
/// Rx buffer bytes.
pub const BUF: usize = 2048;
/// Our address.
pub const MAC: [u8; 6] = ice_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's bounds with the long ones cut down (the one `fast()` of these tests).
pub fn fast() -> Timeouts {
    Timeouts {
        command: Bound::new(ms(5), us(20)),
        nvm_lock: ms(500),
        release: Bound::new(ms(20), ms(1)),
        phy_fw_load: Bound::new(ms(500), ms(10)),
        ..Timeouts::LINUX
    }
}

/// Linux's defaults for the model's device with [`fast`] bounds.
pub fn config(m: &ModelConfig) -> Config {
    let mut c = Config::for_pci(PciKey::new(ice_model::pci_id(m.device))).expect("an ice id");
    c.timeouts = fast();
    c
}

/// The admin queue over fresh simulated memory.
pub fn adminq(sim: &S) -> ControlQueue<Dma> {
    ControlQueue::new(
        ADMINQ,
        sim.alloc(GEO.sq_bytes(), 4096),
        sim.alloc(GEO.rq_bytes(), 4096),
        GEO,
    )
    .expect("admin queue")
}

/// A simulation of `cfg` and an attached controller.
pub fn world(cfg: ModelConfig) -> (S, Ice) {
    let c = config(&cfg);
    world_with(cfg, c)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ice) {
    let sim = Sim::new(IceModel::new(cfg), DMA_BASE);
    let aq = adminq(&sim);
    let ctrl = Controller::new(sim.mmio(), aq, config).expect("controller attaches");
    (sim, ctrl)
}

/// `ice_probe()`'s hardware half: reset, discovery, the package and the PF
/// VSI with `queues` queue pairs.
pub fn bring_up_with(sim: &S, ctrl: &mut Ice, queues: u16) {
    sim.run(ctrl.reset(sim)).expect("reset");
    sim.run(ctrl.discover(sim)).expect("discover");
    let p = pkg::default_package();
    sim.run(ctrl.load_package(sim, &p)).expect("package");
    sim.run(ctrl.add_vsi(sim, 0, queues)).expect("vsi");
}

pub fn bring_up(sim: &S, ctrl: &mut Ice) {
    bring_up_with(sim, ctrl, 1);
}

/// `n` receive buffers.
pub fn rx_buffers(sim: &S, n: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(BUF, 128)).collect()
}

/// Queue pair `i`: Tx started in firmware, Rx configured, filled, enabled,
/// both on vector `i + 1`.
pub fn queue_pair(sim: &S, ctrl: &mut Ice, i: u16) -> (Tx, RxQ, Vec<Dma>) {
    let bytes = RING as usize * 32;
    let mut tx = TxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        i,
        RING,
        ctrl.max_ring(),
    )
    .expect("tx ring");
    sim.run(ctrl.start_tx_queue(sim, &mut tx))
        .expect("tx queue");
    let mut rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        i,
        RING,
        ctrl.max_ring(),
        RxOptions::default(),
    )
    .expect("rx ring");
    ctrl.configure_rx_queue(sim, &rx).expect("rx context");
    let bufs = rx_buffers(sim, RING as usize - 1);
    assert_eq!(
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr)) as usize,
        bufs.len()
    );
    rx.ring_doorbell(sim);
    sim.run(ctrl.enable_rx_queue(sim, i)).expect("rx enable");
    ctrl.map_queue_irq(i, i, i + 1).expect("queue irq");
    (tx, rx, bufs)
}

/// Run the service routine on a 10 ms tick until it reports the link up
/// (or 2 s of virtual time pass).
pub fn wait_link(sim: &S, ctrl: &mut Ice) -> LinkEvent {
    if ctrl.detected().link.up() {
        return LinkEvent::Up {
            speed: ctrl.detected().link.speed(),
        };
    }
    let end = sim.now().saturating_add(Duration::from_secs(2));
    while sim.now() < end {
        sim.advance(ms(10));
        let s = ctrl.service(sim).expect("service");
        if s.link != LinkEvent::NoChange {
            return s.link;
        }
    }
    LinkEvent::NoChange
}

/// Full bring-up to a live link with one queue pair.
pub fn live(cfg: ModelConfig) -> (S, Ice, Tx, RxQ, Vec<Dma>) {
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let (tx, rx, bufs) = queue_pair(&sim, &mut ctrl, 0);
    ctrl.enable_misc_irq(0).expect("misc irq");
    sim.run(ctrl.enable_link_events(&sim)).expect("link events");
    sim.run(ctrl.configure_link(&sim, true))
        .expect("link configuration");
    let ev = wait_link(&sim, &mut ctrl);
    assert!(
        matches!(ev, LinkEvent::Up { .. }),
        "link did not come up: {ev:?}"
    );
    (sim, ctrl, tx, rx, bufs)
}

/// An Ethernet frame.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; eth::frame::ETH_HLEN + payload.len()];
    let n =
        eth::frame::write(&mut f, dst.into(), src.into(), ethertype, payload).expect("frame fits");
    f.truncate(n);
    f
}

/// A frame of `len` bytes to us.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, 0x88B5, &payload)
}

/// Copy `bytes` into a DMA buffer and transmit it.
pub fn transmit(sim: &S, tx: &mut Tx, bytes: &[u8], flags: TxFlags) -> (Dma, TxHandle) {
    let mut buf = sim.alloc(bytes.len().max(64), 64);
    buf.write_bytes(0, bytes);
    buf.sync_for_device(0, bytes.len());
    let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), flags)
        .expect("transmit");
    (buf, h)
}

/// Inject `bytes` from the wire and consume what `rx` delivers.
pub fn inject(sim: &S, rx: &mut RxQ, bytes: &[u8]) -> Option<Rx> {
    let delivered = sim.with_device(|m, cx| m.inject_frame(cx, bytes));
    assert!(delivered, "model dropped the frame");
    rx.receive(sim)
}

/// The bytes of a received piece.
pub fn frame_bytes(bufs: &[Dma], f: &RxFrame) -> Vec<u8> {
    let buf = &bufs[f.slot.0 as usize];
    let mut v = vec![0u8; usize::from(f.len)];
    buf.sync_for_cpu(0, v.len());
    buf.read_bytes(0, &mut v);
    v
}

/// A register through the model (no side effects).
pub fn reg(sim: &S, off: usize) -> u32 {
    sim.with_device(|m, _| m.reg(off))
}
