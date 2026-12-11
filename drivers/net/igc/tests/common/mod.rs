//! Shared scaffolding for the scenario tests: a simulated I225, helpers to
//! identify and bring the controller up, rings and frames.
#![allow(dead_code, unreachable_pub, unused_imports)]

use core::time::Duration;

use eth::MacAddr;
use eth::ip::Ipv4Addrs;
use hw::{Bound, PciId, PciKey};
use igc::ctrl::{Config, Controller, LinkEvent, RxMode, Timeouts};
use igc::irq::IntMode;
use igc::rx::{Rx, RxFrame, RxQueue};
use igc::tx::{Segment, TxFlags, TxHandle, TxQueue};
use igc::{Error, IrqHandle};
use igc_model::{IgcModel, ModelConfig};
use sim::{BusAddr, DmaBuffer, Sim, SimDma, SimMmio};

pub use hw::time::{ms, us};
pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<IgcModel>;
pub type M = SimMmio<IgcModel>;
pub type Dma = SimDma<IgcModel>;
pub type Ctrl = Controller<M>;
pub type Tx = TxQueue<M, Dma>;
pub type RxQ = RxQueue<M, Dma>;

/// Descriptors per ring in tests (`IGC_MIN_TXD`).
pub const RING: u32 = 64;
/// Rx buffer size (`IGC_RXBUFFER_2048`).
pub const BUF: usize = 2048;
/// Our MAC in the model's NVM.
pub const MAC: [u8; 6] = igc_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's defaults for the model's id, polled (legacy interrupts).
pub fn config(cfg: &ModelConfig) -> Config {
    let mut c = Config::for_pci(igc_model::pci_key(cfg)).expect("id is in igc_pci_tbl");
    c.int_mode = IntMode::Legacy;
    c
}

/// [`Timeouts::LINUX`] with the waits a fault test runs out shortened.
pub fn fast() -> Timeouts {
    Timeouts {
        mdic: Bound::new(ms(2), us(50)),
        eerd: Bound::new(ms(2), us(5)),
        swfw_sync: Bound::new(ms(10), ms(5)),
        master_disable: Bound::new(ms(4), ms(2)),
        ..Timeouts::LINUX
    }
}

/// A simulation with a model built from `cfg` and a controller attached
/// with [`config`].
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let c = config(&cfg);
    world_with(cfg, c)
}

#[allow(clippy::large_types_passed_by_value)] // D7.6: `(ModelConfig, Config)` by value
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(IgcModel::new(cfg), sim::DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

/// `igc_probe()`'s hardware half. Returns the MAC address.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    sim.run(ctrl.identify(sim, None)).expect("identify")
}

/// One Tx and one Rx ring of `count` descriptors.
pub fn rings(sim: &S, ctrl: &Ctrl, count: u32) -> (Tx, RxQ) {
    let bytes = Ctrl::ring_bytes(count);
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

/// `igc_open()` from power-up to `igc_up()`.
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
    sim.run(ctrl.power_up_link(sim)).expect("power up link");
    sim.run(ctrl.configure(sim, tx, rx, mode))
        .expect("configure");
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    assert_eq!(posted as usize, bufs.len().min(rx.count() as usize - 1));
    rx.ring_doorbell(sim);
    ctrl.up(sim);
}

/// Run the watchdog every 100 ms of virtual time until it reports a
/// transition (or 10 s pass). A polled caller reads `ICR` (an LSC sets
/// `get_link_status`) and re-arms, as an interrupt handler would.
pub fn wait_link(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    let irq = ctrl.irq_handle();
    for _ in 0..100 {
        let w = sim.run(ctrl.watchdog(sim))?;
        if w.event != LinkEvent::NoChange {
            return Ok(w.event);
        }
        sim.advance(ms(100));
        ctrl.on_irq(irq.take_irq());
        irq.rearm_queue(1);
    }
    Ok(LinkEvent::NoChange)
}

/// Full bring-up to a live link.
pub fn live(cfg: ModelConfig) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
    let c = config(&cfg);
    live_with(cfg, c)
}

#[allow(clippy::large_types_passed_by_value)]
pub fn live_with(cfg: ModelConfig, config: Config) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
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

/// An IPv4/UDP or TCP frame from [`PEER`] with correct checksums.
pub fn ipv4_frame(
    dst: [u8; 6],
    tcp: bool,
    src_ip: [u8; 4],
    dst_ip: [u8; 4],
    sport: u16,
    dport: u16,
    payload: &[u8],
) -> Vec<u8> {
    let a = Ipv4Addrs {
        dst_mac: MacAddr(dst),
        src_mac: MacAddr(PEER),
        src: src_ip,
        dst: dst_ip,
    };
    let mut f = vec![0u8; 14 + 20 + 20 + payload.len()];
    let n = if tcp {
        eth::ip::tcp_frame(&mut f, a, sport, dport, payload)
    } else {
        eth::ip::udp_frame(&mut f, a, sport, dport, payload)
    }
    .expect("frame fits");
    f.truncate(n);
    f
}

/// Copy `bytes` into a fresh DMA buffer and transmit it as one segment.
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
    buf.read_bytes(usize::from(f.data_offset), &mut v);
    v
}

pub fn posted_addrs(bufs: &[Dma]) -> Vec<BusAddr> {
    bufs.iter().map(DmaBuffer::bus_addr).collect()
}

/// A register through the model (no side effects).
pub fn reg(sim: &S, off: usize) -> u32 {
    sim.with_device(|m, _| m.reg(off))
}
