//! Shared scaffolding for the scenario tests: a simulated PF, helpers to
//! bring the controller up, build rings and frames.
#![allow(
    dead_code,
    unreachable_pub,
    unused_imports,
    clippy::large_types_passed_by_value
)]

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Bound, PciKey};
use i40e::ctrl::{
    AqMemory, Config, Controller, Filter, FilterState, LinkChange, MacAddr, RxMode, Timeouts,
    default_filters,
};
use i40e::irq::IntMode;
use i40e::rx::{Rx, RxFrame, RxQueue};
use i40e::tx::{Segment, TxFlags, TxHandle, TxQueue, ring_bytes};
use i40e::{AdminQueue, Error, IrqHandle};
use i40e_model::{I40eModel, ModelConfig};
use sim::{BusAddr, DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<I40eModel>;
pub type Mm = SimMmio<I40eModel>;
pub type Dma = SimDma<I40eModel>;
pub type Ix = Controller<Mm, Dma>;
pub type Tx = TxQueue<Mm, Dma>;
pub type RxQ = RxQueue<Mm, Dma>;

/// Admin Queue descriptors in tests.
pub const AQ_LEN: u16 = 32;
/// Descriptors per LAN ring in tests (`I40E_MIN_NUM_DESCRIPTORS`).
pub const RING: u32 = 64;
/// Rx buffer size.
pub const BUF: usize = 2048;
/// Our address.
pub const MAC: [u8; 6] = i40e_model::DEFAULT_MAC;
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's bounds with the long ones cut down (the one `fast()` of this
/// crate's tests).
pub fn fast() -> Timeouts {
    Timeouts {
        pf_reset_retry: Bound::new(ms(200), ms(10)),
        asq_cmd: Bound::new(ms(5), us(50)),
        aq_ready: Bound::new(ms(60), ms(10)),
        nvm_resource: Bound::new(ms(100), ms(10)),
        nvm_release: Bound::new(ms(20), ms(1)),
        ..Timeouts::LINUX
    }
}

/// Linux's defaults for the model's device, a small Admin Queue, legacy
/// interrupts, fast bounds.
pub fn config(m: &ModelConfig) -> Config {
    let mut c = Config::for_pci(PciKey::new(i40e_model::pci_id(m.device))).expect("an i40e id");
    c.aq_len = AQ_LEN;
    c.int_mode = IntMode::Legacy;
    c.timeouts = fast();
    c
}

/// Admin Queue memory for `c`.
pub fn aq_memory(sim: &S, c: &Config) -> AqMemory<Dma> {
    let ring = AdminQueue::<Dma>::ring_bytes(c.aq_len);
    AqMemory {
        asq: sim.alloc(ring, 4096),
        asq_buf: sim.alloc(usize::from(c.aq_buf_len), 4096),
        arq: sim.alloc(ring, 4096),
        arq_bufs: sim.alloc(usize::from(c.aq_len) * usize::from(c.aq_buf_len), 4096),
    }
}

/// A simulation of `cfg` and a controller attached with [`config`].
pub fn world(cfg: ModelConfig) -> (S, Ix) {
    let c = config(&cfg);
    world_with(cfg, c)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ix) {
    let sim = Sim::new(I40eModel::new(cfg), DMA_BASE);
    let mem = aq_memory(&sim, &config);
    let ctrl = Controller::new(sim.mmio(), mem, config).expect("controller attaches");
    (sim, ctrl)
}

/// `i40e_probe()`'s hardware half: reset, Admin Queue, capabilities,
/// address, HMC, switch. Returns the station address.
pub fn bring_up(sim: &S, ctrl: &mut Ix) -> [u8; 6] {
    sim.run(ctrl.reset(sim)).expect("reset");
    sim.run(ctrl.init_adminq(sim)).expect("admin queue");
    sim.run(ctrl.discover(sim)).expect("capabilities");
    let mac = sim.run(ctrl.read_mac_addr(sim)).expect("mac address");
    let l = ctrl.hmc_layout().expect("hmc layout");
    ctrl.init_hmc(sim, sim.alloc(l.fpm_size as usize, 4096))
        .expect("hmc");
    sim.run(ctrl.setup_switch(sim)).expect("switch");
    // i40e_config_netdev()'s address and broadcast filters, pushed as the
    // service task's i40e_sync_filters_subtask() would.
    let mut f = default_filters(MacAddr(mac));
    let r = sim
        .run(ctrl.sync_filters(sim, &mut f, RxMode::default()))
        .expect("filters");
    assert_eq!((r.added, r.failed), (2, 0));
    mac
}

/// One Tx and one Rx ring of `count` descriptors on queue `index`.
pub fn rings_on(sim: &S, ctrl: &Ix, index: u16, count: u32) -> (Tx, RxQ) {
    let tx = TxQueue::new(
        sim.alloc(ring_bytes(count), 4096),
        ctrl.mmio_handle(),
        index,
        count,
        ctrl.max_ring(),
    )
    .expect("tx ring");
    let rx = RxQueue::new(
        sim.alloc(count as usize * 16, 4096),
        ctrl.mmio_handle(),
        index,
        count,
        ctrl.max_ring(),
        ctrl.config().rx_options(),
    )
    .expect("rx ring");
    (tx, rx)
}

/// `n` receive buffers.
pub fn rx_buffers(sim: &S, n: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(BUF, 128)).collect()
}

/// `i40e_vsi_configure()` for one pair, buffers posted, `up`.
pub fn configure(sim: &S, ctrl: &mut Ix, tx: &mut Tx, rx: &mut RxQ, bufs: &[Dma]) {
    ctrl.configure_tx_ring(sim, tx).expect("tx context");
    ctrl.configure_rx_ring(sim, rx).expect("rx context");
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    assert_eq!(posted as usize, bufs.len().min(rx.count() as usize - 1));
    rx.ring_doorbell(sim);
    sim.run(ctrl.up(sim)).expect("up");
}

/// Take interrupts and run the service task until a link transition (or
/// 2 s of virtual time).
pub fn wait_link(sim: &S, ctrl: &mut Ix) -> Result<Option<LinkChange>, Error> {
    let irq = ctrl.irq_handle();
    let end = sim.now().saturating_add(Duration::from_secs(2));
    while sim.now() < end {
        if sim.irq_asserted() {
            let ev = irq.take_irq();
            if ctrl.on_irq(ev) {
                let (rep, _) = sim.run(ctrl.service(sim))?;
                irq.rearm();
                if rep.link.is_some() {
                    return Ok(rep.link);
                }
            } else {
                irq.rearm();
            }
        }
        sim.advance(ms(5));
    }
    Ok(None)
}

/// Full bring-up to a live link.
pub fn live(cfg: ModelConfig) -> (S, Ix, Tx, RxQ, Vec<Dma>) {
    let c = config(&cfg);
    live_with(cfg, c)
}

pub fn live_with(cfg: ModelConfig, config: Config) -> (S, Ix, Tx, RxQ, Vec<Dma>) {
    let (sim, mut ctrl) = world_with(cfg, config);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings_on(&sim, &ctrl, 0, RING);
    let bufs = rx_buffers(&sim, RING as usize - 1);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    if !ctrl.link().up() {
        let ev = wait_link(&sim, &mut ctrl).expect("service");
        assert!(
            matches!(ev, Some(LinkChange::Up(_))),
            "link did not come up: {ev:?}"
        );
    }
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

/// Inject `bytes` from the wire and consume what `rx` delivers.
pub fn inject(sim: &S, rx: &mut RxQ, bytes: &[u8]) -> Option<Rx> {
    let delivered = sim.with_device(|m, cx| m.inject_frame(cx, bytes));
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
