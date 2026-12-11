//! Shared scaffolding for the scenario tests: a simulated port, helpers
//! to bring the controller up, build rings and frames.
#![allow(
    dead_code,
    unreachable_pub,
    unused_imports,
    clippy::large_types_passed_by_value
)]

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Bound, PciKey};
use ixgbe::ctrl::{Config, Controller, LinkEvent, RxMode, Timeouts};
use ixgbe::irq::IntMode;
use ixgbe::rx::{Rx, RxFrame, RxQueue};
use ixgbe::tx::{Segment, TxFlags, TxHandle, TxQueue};
use ixgbe::{Error, IrqHandle};
use ixgbe_model::{IxgbeModel, ModelConfig};
use sim::{BusAddr, DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<IxgbeModel>;
pub type Mm = SimMmio<IxgbeModel>;
pub type Dma = SimDma<IxgbeModel>;
pub type Ix = Controller<Mm>;
pub type Tx = TxQueue<Mm, Dma>;
pub type RxQ = RxQueue<Mm, Dma>;

/// Descriptors per ring in tests (`IXGBE_MIN_TXD`).
pub const RING: u32 = 64;
/// Rx buffer size (`IXGBE_RXBUFFER_2K`).
pub const BUF: usize = 2048;
/// Our address in the model's `RAR[0]`.
pub const MAC: [u8; 6] = ixgbe_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's bounds with the long waits cut down (the one `fast()` of this
/// crate's tests).
pub fn fast() -> Timeouts {
    Timeouts {
        swfw_sync: Bound::new(ms(20), ms(5)),
        swsm: Bound::new(us(500), us(50)),
        kx_an_complete: Bound::new(ms(500), ms(100)),
        host_if: Bound::new(ms(5), ms(1)),
        i2c_retry_pause: ms(1),
        ..Timeouts::LINUX
    }
}

/// Linux's defaults for the model's device, legacy interrupts, fast
/// bounds.
pub fn config(m: &ModelConfig) -> Config {
    let mut c = Config::for_pci(PciKey::new(ixgbe_model::pci_id(m.device))).expect("an ixgbe id");
    c.int_mode = IntMode::Legacy;
    c.timeouts = fast();
    c
}

/// A simulation of `cfg` and a controller attached with [`config`].
pub fn world(cfg: ModelConfig) -> (S, Ix) {
    let c = config(&cfg);
    world_with(cfg, c)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ix) {
    let sim = Sim::new(IxgbeModel::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

/// `ixgbe_probe()`'s hardware half: reset, NVM checksum, MAC address.
pub fn bring_up(sim: &S, ctrl: &mut Ix) -> [u8; 6] {
    sim.run(ctrl.reset(sim)).expect("reset");
    sim.run(ctrl.validate_nvm_checksum(sim))
        .expect("nvm checksum");
    ctrl.read_mac_addr(sim).expect("mac address")
}

/// One Tx and one Rx ring of `count` descriptors on queue `index`.
pub fn rings_on(sim: &S, ctrl: &Ix, index: u16, count: u32) -> (Tx, RxQ) {
    let bytes = Ix::ring_bytes(count);
    let tx = TxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        index,
        count,
        ctrl.max_ring(),
    )
    .expect("tx ring");
    let rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        index,
        count,
        ctrl.max_ring(),
        ctrl.rx_options(),
    )
    .expect("rx ring");
    (tx, rx)
}

pub fn rings(sim: &S, ctrl: &Ix, count: u32) -> (Tx, RxQ) {
    rings_on(sim, ctrl, 0, count)
}

/// `n` receive buffers.
pub fn rx_buffers(sim: &S, n: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(BUF, 128)).collect()
}

/// `ixgbe_configure()` to `ixgbe_up_complete()`.
pub fn configure(sim: &S, ctrl: &mut Ix, tx: &mut Tx, rx: &mut RxQ, bufs: &[Dma]) {
    configure_mode(sim, ctrl, tx, rx, bufs, RxMode::default());
}

pub fn configure_mode(
    sim: &S,
    ctrl: &mut Ix,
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
    sim.run(ctrl.up(sim)).expect("up");
}

/// Run the watchdog on its deadlines until it reports a link transition
/// (or 10 s of virtual time pass).
pub fn wait_link(sim: &S, ctrl: &mut Ix) -> Result<LinkEvent, Error> {
    let irq = ctrl.irq_handle();
    let end = sim.now().saturating_add(Duration::from_secs(10));
    while sim.now() < end {
        let (ev, next) = sim.run(ctrl.watchdog(sim))?;
        if ev != LinkEvent::NoChange {
            return Ok(ev);
        }
        let step = next.since(sim.now()).min(ms(100)).max(ms(1));
        sim.advance(step);
        ctrl.on_irq(irq.take_irq());
        irq.rearm_other(ctrl.lsc_armed());
    }
    Ok(LinkEvent::NoChange)
}

/// Full bring-up to a live link.
pub fn live(cfg: ModelConfig) -> (S, Ix, Tx, RxQ, Vec<Dma>) {
    let c = config(&cfg);
    live_with(cfg, c)
}

pub fn live_with(cfg: ModelConfig, config: Config) -> (S, Ix, Tx, RxQ, Vec<Dma>) {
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

/// An Ethernet frame.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; eth::frame::ETH_HLEN + payload.len()];
    let n =
        eth::frame::write(&mut f, dst.into(), src.into(), ethertype, payload).expect("frame fits");
    f.truncate(n);
    f
}

/// A frame of `len` bytes to us with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, 0x88B5, &payload)
}

/// Copy `bytes` into a fresh DMA buffer and transmit it.
pub fn transmit(sim: &S, tx: &mut Tx, bytes: &[u8]) -> (Dma, TxHandle) {
    transmit_with(sim, tx, bytes, TxFlags::default())
}

pub fn transmit_with(sim: &S, tx: &mut Tx, bytes: &[u8], flags: TxFlags) -> (Dma, TxHandle) {
    let mut buf = sim.alloc(bytes.len().max(64), 64);
    buf.write_bytes(0, bytes);
    buf.sync_for_device(0, bytes.len());
    let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), flags)
        .expect("transmit");
    (buf, h)
}

/// Inject `bytes` from the wire and consume what queue `rx` delivers.
pub fn inject(sim: &S, rx: &mut RxQ, bytes: &[u8]) -> Option<Rx> {
    let delivered = sim.with_device(|m, bus| m.inject_frame(bus, bytes));
    assert!(delivered, "model refused the frame");
    rx.receive(sim)
}

/// The bytes of a received piece.
pub fn frame_bytes(bufs: &[Dma], posted: &[BusAddr], f: &RxFrame) -> Vec<u8> {
    let addr = posted[f.slot.0 as usize];
    let buf = bufs
        .iter()
        .find(|b| b.bus_addr() == addr)
        .expect("slot maps to a buffer");
    let mut v = vec![0u8; usize::from(f.len)];
    buf.sync_for_cpu(0, v.len());
    buf.read_bytes(0, &mut v);
    v
}

pub fn posted_addrs(bufs: &[Dma]) -> Vec<BusAddr> {
    bufs.iter().map(DmaBuffer::bus_addr).collect()
}

/// A register through the model (no side effects).
pub fn reg(sim: &S, off: usize) -> u32 {
    sim.with_device(|m, _| m.reg(off))
}

pub fn irq(ctrl: &Ix) -> IrqHandle<Mm> {
    ctrl.irq_handle()
}
