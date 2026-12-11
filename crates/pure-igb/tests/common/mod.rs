//! Shared scaffolding for the scenario tests: a simulated 82576, helpers
//! to bring the controller up, build rings and frames, and assertions
//! over the access trace.
#![allow(dead_code, unreachable_pub, unused_imports)]

use core::time::Duration;

use pure_igb::ctrl::{Config, Controller, LinkEvent, RxMode};
use pure_igb::irq::IntMode;
use pure_igb::rx::{Rx, RxFrame, RxQueue};
use pure_igb::tx::{Segment, TxFlags, TxHandle, TxQueue};
use pure_igb::{Error, PciId};
use pure_igb_model::{IgbModel, ModelConfig};
use pure_sim::{BusAddr, DmaBuffer, Sim, SimDma};

pub use pure_sim::trace::{count_writes, find_write, writes};

pub type S = Sim<IgbModel>;
pub type Ctrl = Controller<S>;
pub type Tx = TxQueue<S>;
pub type RxQ = RxQueue<S>;
pub type Dma = SimDma<IgbModel>;

/// QEMU's `-device igb`: the 82576.
pub const QEMU_ID: PciId = PciId::new(0x8086, 0x10c9);
/// Descriptors per ring in tests (`IGB_MIN_TXD`).
pub const RING: u32 = 64;
/// Rx buffer size (`IGB_RXBUFFER_2048`).
pub const BUF: usize = 2048;
/// Our MAC in the model's NVM.
pub const MAC: [u8; 6] = pure_igb_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Linux's defaults for the 82576, polled (legacy interrupt mode).
pub fn config() -> Config {
    let mut c = Config::for_pci(QEMU_ID).expect("82576 is in igb_pci_tbl");
    c.int_mode = IntMode::Legacy;
    c
}

/// A simulation with a model built from `cfg` and a controller attached
/// with [`config`].
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, &config())
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(IgbModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config).expect("controller attaches");
    (sim, ctrl)
}

/// `igb_probe()`'s hardware half: reset, validate the NVM checksum, read
/// the MAC address. Returns the address.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    sim.run(ctrl.reset(sim)).expect("reset");
    sim.run(ctrl.validate_nvm_checksum(sim))
        .expect("nvm checksum");
    sim.run(ctrl.read_mac_addr(sim)).expect("mac address")
}

/// One Tx and one Rx ring of `count` descriptors each, over fresh DMA.
pub fn rings(sim: &S, ctrl: &Ctrl, count: u32) -> (Tx, RxQ) {
    let bytes = Controller::<S>::ring_bytes(count);
    let tx = TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, count).expect("tx ring");
    let rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        count,
        ctrl.rx_options(),
    )
    .expect("rx ring");
    (tx, rx)
}

/// `n` receive buffers.
pub fn rx_buffers(sim: &S, n: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(BUF, 128)).collect()
}

/// Everything from `igb_configure()` to `igb_up()`: filters and rings
/// programmed, every buffer in `bufs` posted, `RDT` rung, interrupts on.
pub fn configure(sim: &S, ctrl: &mut Ctrl, tx: &mut Tx, rx: &mut RxQ, bufs: &[Dma]) {
    configure_mode(sim, ctrl, tx, rx, bufs, RxMode::default());
}

pub fn configure_mode(
    sim: &S,
    ctrl: &mut Ctrl,
    tx: &mut Tx,
    rx: &mut RxQ,
    bufs: &[Dma],
    mode: RxMode<'_>,
) {
    sim.run(ctrl.configure(sim, tx, rx, mode))
        .expect("configure");
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    assert_eq!(posted as usize, bufs.len().min(rx.count() as usize - 1));
    rx.ring_doorbell(sim);
    ctrl.up(sim);
}

/// Run the watchdog every 100 ms of virtual time until it reports a link
/// transition (or 10 s pass).
pub fn wait_link(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    for _ in 0..100 {
        let ev = sim.run(ctrl.watchdog(sim))?;
        if ev != LinkEvent::NoChange {
            return Ok(ev);
        }
        sim.advance(ms(100));
        // A polled caller reads ICR (an LSC sets get_link_status) and
        // re-arms the causes the read auto-masked (igb_ring_irq_enable()).
        let _ = ctrl.handle_icr(sim);
        ctrl.rearm_queue(sim, 1);
    }
    Ok(LinkEvent::NoChange)
}

/// Full bring-up to a live link; returns the rings and posted buffers.
pub fn live(cfg: ModelConfig) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
    live_with(cfg, &config())
}

pub fn live_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
    let (sim, mut ctrl) = world_with(cfg, config);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize - 1);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let ev = wait_link(&sim, &mut ctrl).expect("watchdog");
    assert!(
        matches!(ev, LinkEvent::Up { .. }),
        "link did not come up: {ev:?}"
    );
    (sim, ctrl, tx, rx, bufs)
}

/// An Ethernet frame: `dst`, `src`, `ethertype`, then `payload`.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(14 + payload.len());
    f.extend_from_slice(&dst);
    f.extend_from_slice(&src);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f.extend_from_slice(payload);
    f
}

/// A frame of `len` bytes addressed to us with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, 0x88B5, &payload)
}

/// Copy `bytes` into a fresh DMA buffer and transmit it as one segment.
pub fn transmit(sim: &S, tx: &mut Tx, bytes: &[u8]) -> (Dma, TxHandle) {
    transmit_with(sim, tx, bytes, TxFlags::default())
}

pub fn transmit_with(sim: &S, tx: &mut Tx, bytes: &[u8], flags: TxFlags) -> (Dma, TxHandle) {
    let mut buf = sim.alloc(bytes.len().max(64), 64);
    buf.write_bytes(0, bytes);
    let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), flags)
        .expect("transmit");
    (buf, h)
}

/// Inject `bytes` from the wire and consume what the ring delivers.
pub fn inject(sim: &S, rx: &mut RxQ, bytes: &[u8]) -> Option<Rx> {
    let delivered = sim.with_device(|m, bus| m.inject_frame(bus, bytes));
    assert!(delivered, "model refused the frame");
    sim.tick();
    rx.receive(sim)
}

/// The bytes of a received piece from the buffer posted at its slot.
pub fn frame_bytes(bufs: &[Dma], posted: &[BusAddr], f: &RxFrame) -> Vec<u8> {
    let addr = posted[f.slot.0 as usize];
    let buf = bufs
        .iter()
        .find(|b| b.bus_addr() == addr)
        .expect("slot maps to a buffer");
    let mut v = vec![0u8; usize::from(f.len)];
    buf.read_bytes(0, &mut v);
    v
}

pub fn posted_addrs(bufs: &[Dma]) -> Vec<BusAddr> {
    bufs.iter().map(DmaBuffer::bus_addr).collect()
}

/// A register value through the model (no side effects).
pub fn reg(sim: &S, off: usize) -> u32 {
    sim.with_device(|m, _| m.reg(off))
}
