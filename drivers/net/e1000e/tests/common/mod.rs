//! Shared scaffolding for the scenario tests: a simulated 82574L, helpers
//! to bring the controller up, build rings and frames, and assertions
//! over the access trace.
#![allow(dead_code, unreachable_pub, unused_imports)]

use core::time::Duration;

use e1000e::ctrl::{Config, Controller, LinkEvent, RxMode, Timeouts};
use e1000e::rx::{Rx, RxFrame, RxQueue};
use e1000e::tx::{Segment, TxFlags, TxHandle, TxQueue};
use e1000e::wire::DESC_SIZE;
use e1000e::{Error, PciId};
use e1000e_model::{E1000eModel, ModelConfig};
use eth::MacAddr;
use hw::Bound;
use hw::pci::{PciKey, vendor};
pub use hw::time::{ms, s, us};
use sim::{BusAddr, DmaBuffer, Sim, SimDma, SimMmio};

pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<E1000eModel>;
pub type Mm = SimMmio<E1000eModel>;
pub type Dma = SimDma<E1000eModel>;
pub type Ctrl = Controller<Mm>;
pub type Tx = TxQueue<Mm, Dma>;
pub type RxQ = RxQueue<Mm, Dma>;

/// QEMU's `-device e1000e`: the 82574L.
pub const QEMU_ID: PciId = PciId::new(vendor::INTEL, 0x10d3);
/// Descriptors per ring in tests.
pub const RING: u32 = 64;
/// Rx buffer size (Linux `rx_buffer_len`).
pub const BUF: usize = 2048;
/// Our MAC in the model's EEPROM.
pub const MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's defaults for the 82574L.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(QEMU_ID)).expect("82574L is in e1000_pci_tbl")
}

/// Linux's bounds with the long waits a fault test sits through cut down.
pub fn fast() -> Timeouts {
    Timeouts {
        mdic_ready: Bound::new(ms(5), us(50)),
        eerd_done: Bound::new(ms(5), us(5)),
        autoneg_complete: Bound::new(ms(500), ms(100)),
        ..Timeouts::LINUX
    }
}

/// A simulation with a model built from `cfg` and a controller attached
/// with Linux's defaults for the 82574L.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

#[allow(clippy::needless_pass_by_value, clippy::large_types_passed_by_value)] // D7.6: by value
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(E1000eModel::new(cfg), sim::DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), None, config).expect("controller attaches");
    (sim, ctrl)
}

/// `e1000_probe()`'s hardware half: reset, validate the NVM checksum, read
/// the MAC address. Returns the address.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    sim.run(ctrl.reset(sim)).expect("reset");
    sim.run(ctrl.validate_nvm_checksum(sim))
        .expect("nvm checksum");
    sim.run(ctrl.read_mac_addr(sim)).expect("mac address")
}

/// One Tx and one Rx ring of `count` descriptors each, over fresh DMA.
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
    (0..n).map(|_| sim.alloc(BUF, 64)).collect()
}

/// Everything from `e1000_configure()` to `e1000e_up()`: filters and rings
/// programmed, every buffer in `bufs` posted, `RDT` rung, interrupts on.
pub fn configure(sim: &S, ctrl: &mut Ctrl, tx: &mut Tx, rx: &mut RxQ, bufs: &[Dma]) {
    sim.run(ctrl.configure(sim, tx, rx, RxMode::default()))
        .expect("configure");
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    assert_eq!(posted as usize, bufs.len().min(rx.count() as usize - 1));
    rx.ring_doorbell(sim).expect("rdt");
    ctrl.up(sim);
}

/// Run the watchdog every 100 ms of virtual time until it reports a link
/// transition (or 10 s pass).
pub fn wait_link(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    for _ in 0..100 {
        let (ev, _next) = sim.run(ctrl.watchdog(sim, sim.now()))?;
        if ev != LinkEvent::NoChange {
            return Ok(ev);
        }
        sim.advance(ms(100));
    }
    Ok(LinkEvent::NoChange)
}

/// Full bring-up to a live link; returns the rings and posted buffers.
pub fn live(cfg: ModelConfig) -> (S, Ctrl, Tx, RxQ, Vec<Dma>) {
    let (sim, mut ctrl) = world(cfg);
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

/// An Ethernet frame: `dst`, `src`, `ethertype`, then `payload`
/// (`eth::frame::write`).
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; eth::frame::ETH_HLEN + payload.len()];
    let n = eth::frame::write(&mut f, MacAddr(dst), MacAddr(src), ethertype, payload)
        .expect("frame fits");
    f.truncate(n);
    f
}

/// A frame of `len` bytes addressed to us with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, eth::frame::ETH_P_IP, &payload)
}

/// Copy `bytes` into a fresh DMA buffer and transmit it as one segment.
pub fn transmit(sim: &S, tx: &mut Tx, bytes: &[u8]) -> (Dma, TxHandle) {
    let mut buf = sim.alloc(bytes.len().max(64), 64);
    buf.write_bytes(0, bytes);
    buf.sync_for_device(0, bytes.len());
    let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    (buf, h)
}

/// Inject `bytes` from the wire and consume what the ring delivers.
pub fn inject(sim: &S, rx: &mut RxQ, bytes: &[u8]) -> Option<Rx> {
    let delivered = sim.with_device(|m, cx| m.inject_frame(cx, bytes));
    assert!(delivered, "model refused the frame");
    sim.tick();
    rx.receive(sim)
}

/// The bytes of a received frame from the buffer posted at its slot.
pub fn frame_bytes(bufs: &[Dma], posted: &[BusAddr], f: &RxFrame) -> Vec<u8> {
    // `posted[i]` is what the ring holds in slot i.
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

pub const fn desc_bytes(count: u32) -> usize {
    count as usize * DESC_SIZE
}

/// What a polled caller does with an interrupt: the handle reads and acks
/// `ICR`, the controller applies it.
pub fn take_irq(ctrl: &mut Ctrl) -> e1000e::irq::IrqEvents {
    let irq = ctrl.irq_handle().take_irq();
    ctrl.on_irq(&irq);
    irq.events
}

/// One watchdog run at the current virtual time; the next deadline is
/// dropped (the tests drive time themselves).
pub fn watchdog(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    sim.run(ctrl.watchdog(sim, sim.now())).map(|(ev, _next)| ev)
}
