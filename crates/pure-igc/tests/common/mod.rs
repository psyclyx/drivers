//! Shared scaffolding for the scenario tests: a simulated I225, helpers to
//! probe and bring the controller up, rings and frames.
#![allow(dead_code, unreachable_pub, unused_imports)]

use core::time::Duration;

use pure_igc::ctrl::{Config, Controller, LinkEvent, RxMode};
use pure_igc::irq::IntMode;
use pure_igc::quirks::{VENDOR_INTEL, dev_id};
use pure_igc::rx::{Rx, RxFrame, RxQueue};
use pure_igc::tx::{Segment, TxFlags, TxHandle, TxQueue};
use pure_igc::{Error, PciId};
use pure_igc_model::{IgcModel, ModelConfig};
use pure_sim::{BusAddr, DmaBuffer, Sim, SimDma};

pub use pure_sim::trace::{count_writes, find_write, writes};

pub type S = Sim<IgcModel>;
pub type Ctrl = Controller<S>;
pub type Tx = TxQueue<S>;
pub type RxQ = RxQueue<S>;
pub type Dma = SimDma<IgcModel>;

/// The model's default id: an I225-LM.
pub const ID: PciId = PciId::new(VENDOR_INTEL, dev_id::I225_LM);
/// Descriptors per ring in tests (`IGC_MIN_TXD`).
pub const RING: u32 = 64;
/// Rx buffer size (`IGC_RXBUFFER_2048`).
pub const BUF: usize = 2048;
/// Our MAC in the model's NVM.
pub const MAC: [u8; 6] = pure_igc_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Linux's defaults for the model's id, polled (legacy interrupts).
pub fn config() -> Config {
    config_for(ID)
}

pub fn config_for(id: PciId) -> Config {
    let mut c = Config::for_pci(id).expect("id is in igc_pci_tbl");
    c.int_mode = IntMode::Legacy;
    c
}

/// A simulation with a model built from `cfg` and a controller attached
/// with [`config`].
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let id = PciId::new(VENDOR_INTEL, cfg.device_id);
    world_with(cfg, &config_for(id))
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(IgcModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config).expect("controller attaches");
    (sim, ctrl)
}

/// `igc_probe()`'s hardware half. Returns the MAC address.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    sim.run(ctrl.probe(sim, None)).expect("probe")
}

/// One Tx and one Rx ring of `count` descriptors.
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
/// transition (or 10 s pass).
pub fn wait_link(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    for _ in 0..100 {
        let ev = sim.run(ctrl.watchdog(sim))?;
        if ev != LinkEvent::NoChange {
            return Ok(ev);
        }
        sim.advance(ms(100));
        // A polled caller reads ICR (LSC sets get_link_status) and re-arms.
        let _ = ctrl.handle_icr(sim);
        ctrl.rearm_queue(sim, 1);
    }
    Ok(LinkEvent::NoChange)
}

/// Full bring-up to a live link.
pub fn live(cfg: ModelConfig) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
    let id = PciId::new(VENDOR_INTEL, cfg.device_id);
    live_with(cfg, &config_for(id))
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

/// An Ethernet frame.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(14 + payload.len());
    f.extend_from_slice(&dst);
    f.extend_from_slice(&src);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f.extend_from_slice(payload);
    f
}

/// A frame of `len` bytes to us with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, 0x88B5, &payload)
}

/// An IPv4/UDP or TCP frame with correct checksums.
pub fn ipv4_frame(
    dst: [u8; 6],
    tcp: bool,
    src_ip: [u8; 4],
    dst_ip: [u8; 4],
    sport: u16,
    dport: u16,
    payload: &[u8],
) -> Vec<u8> {
    let l4_len = if tcp { 20 } else { 8 } + payload.len();
    let mut ip = vec![0u8; 20];
    ip[0] = 0x45;
    ip[2..4].copy_from_slice(&((20 + l4_len) as u16).to_be_bytes());
    ip[8] = 64;
    ip[9] = if tcp { 6 } else { 17 };
    ip[12..16].copy_from_slice(&src_ip);
    ip[16..20].copy_from_slice(&dst_ip);
    let c = !sum16(&ip, 0);
    ip[10..12].copy_from_slice(&c.to_be_bytes());
    let mut l4 = Vec::with_capacity(l4_len);
    l4.extend_from_slice(&sport.to_be_bytes());
    l4.extend_from_slice(&dport.to_be_bytes());
    if tcp {
        l4.extend_from_slice(&[0, 0, 0, 1, 0, 0, 0, 0, 0x50, 0x10, 0xFF, 0xFF, 0, 0, 0, 0]);
    } else {
        l4.extend_from_slice(&(l4_len as u16).to_be_bytes());
        l4.extend_from_slice(&[0, 0]);
    }
    l4.extend_from_slice(payload);
    let pseudo = pseudo_sum(&ip, l4_len);
    let c = !sum16(&l4, pseudo);
    let at = if tcp { 16 } else { 6 };
    l4[at..at + 2].copy_from_slice(&c.to_be_bytes());
    let mut p = ip;
    p.extend_from_slice(&l4);
    frame(dst, PEER, 0x0800, &p)
}

pub fn pseudo_sum(ip: &[u8], l4_len: usize) -> u32 {
    let mut s = 0u32;
    for i in (12..20).step_by(2) {
        s += u32::from(u16::from_be_bytes([ip[i], ip[i + 1]]));
    }
    s + u32::from(ip[9]) + l4_len as u32
}

pub fn sum16(data: &[u8], seed: u32) -> u16 {
    let mut s = seed;
    for c in data.chunks(2) {
        s += u32::from(u16::from_be_bytes([c[0], *c.get(1).unwrap_or(&0)]));
    }
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    s as u16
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
