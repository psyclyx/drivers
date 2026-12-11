//! Shared scaffolding for the scenario tests: a simulated RTL8168h /
//! RTL8125B / RTL8169SC, helpers to bring the controller up, build rings
//! and frames, and assertions over the access trace.
#![allow(dead_code, unreachable_pub)]

use eth::MacAddr;
use eth::frame::{ETH_P_IP, write};
use hw::PciId;
use hw::pci::{PCI_CAP_ID_EXP, PciKey};
use hw::time::{ms, us};
use hw::wait::Bound;
use r8169::Error;
use r8169::ctrl::{Config, Controller, IrqHandle, LinkEvent, Timeouts};
use r8169::fw::Firmware;
use r8169::rx::{Rx, RxQueue};
use r8169::tx::{Segment, TxHandle, TxQueue};
use r8169::wire::TxOpts;
use r8169_model::{Chip, ModelConfig, R8169Model};
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<R8169Model>;
pub type Mm = SimMmio<R8169Model>;
pub type Ctrl = Controller<Mm>;
pub type Dma = SimDma<R8169Model>;
pub type Tx = TxQueue<Dma, Mm>;
pub type RxQ = RxQueue<Dma>;

/// Descriptors per ring in tests.
pub const RING: u32 = 64;
/// Rx buffer size. The descriptors advertise `R8169_RX_BUF_SIZE` (16 KiB)
/// as Linux's do, so buffers are that large.
pub const BUF: usize = 16 << 10;
/// The model's factory address.
pub const MAC: [u8; 6] = [0x00, 0xe0, 0x4c, 0x68, 0x00, 0x01];
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// Linux's bounds with the long waits cut short, for fault tests that
/// wait for a timeout.
pub fn fast() -> Timeouts {
    Timeouts {
        chip_reset: Bound::new(ms(1), us(100)),
        ocp_tx: Bound::new(ms(5), ms(1)),
        ..Timeouts::LINUX
    }
}

pub fn model(chip: Chip) -> ModelConfig {
    ModelConfig {
        chip,
        ..ModelConfig::default()
    }
}

/// Configuration space of the function: Realtek id, a subsystem, and a
/// PCI Express capability (for `pcie_set_readrq()` and `CLKREQ`).
pub fn pci_for(chip: Chip) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(0x10ec, chip.device_id()))
        .with_subsystem(PciId::new(0x1043, 0x8677))
        .with_revision(0x15)
        .with_class(0x02_0000);
    c.add_capability(PCI_CAP_ID_EXP, 0x3c, &[0x02, 0x00]);
    c
}

/// A simulation with `cfg`'s chip and a controller attached with Linux's
/// defaults read from configuration space.
pub fn world(cfg: ModelConfig) -> (S, Ctrl, ConfigBytes) {
    let pci = pci_for(cfg.chip);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("in rtl8169_pci_tbl");
    let (sim, ctrl) = world_with(cfg, config);
    (sim, ctrl, pci)
}

#[allow(clippy::large_types_passed_by_value)] // D7.6: `world_with` takes both by value
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(R8169Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

/// `rtl_init_one()`'s hardware half: reset, read the MAC address, program
/// it. Returns the address.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    sim.run(ctrl.reset(sim)).expect("reset");
    let mac = sim
        .run(ctrl.read_mac_addr(sim))
        .expect("mac read")
        .expect("valid mac");
    sim.run(ctrl.set_mac_addr(sim, mac)).expect("rar set");
    mac
}

/// One Tx and one Rx ring of `count` descriptors each, over fresh DMA.
pub fn rings(sim: &S, ctrl: &Ctrl, count: u32) -> (Tx, RxQ) {
    let bytes = Ctrl::ring_bytes(count);
    let tx = TxQueue::new(
        sim.alloc(bytes, 256),
        ctrl.mmio_handle(),
        count,
        ctrl.chip(),
    )
    .expect("tx ring");
    let rx = RxQueue::new(sim.alloc(bytes, 256), count, ctrl.rx_options()).expect("rx ring");
    (tx, rx)
}

/// `n` receive buffers.
pub fn rx_buffers(sim: &S, n: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(BUF, 64)).collect()
}

/// `rtl_open()`: post every buffer, then `up`.
pub fn open(
    sim: &S,
    ctrl: &mut Ctrl,
    pci: &ConfigBytes,
    tx: &mut Tx,
    rx: &mut RxQ,
    bufs: &[Dma],
    fw: Option<&Firmware<'_>>,
) -> Result<(), Error> {
    let posted = rx.fill(sim, bufs.iter().map(DmaBuffer::bus_addr));
    assert_eq!(posted as usize, bufs.len().min(rx.count() as usize));
    sim.run(ctrl.up(sim, pci, fw, tx, rx))
}

/// The interrupt handler's handle.
pub fn irq(ctrl: &Ctrl) -> IrqHandle<Mm> {
    ctrl.irq_handle()
}

/// Check the link every 50 ms of virtual time until it changes (or 5 s).
pub fn wait_link(sim: &S, ctrl: &mut Ctrl) -> Result<LinkEvent, Error> {
    for _ in 0..100 {
        sim.tick();
        let ev = sim.run(ctrl.check_link(sim))?;
        if ev != LinkEvent::NoChange {
            return Ok(ev);
        }
        sim.advance(ms(50));
    }
    Ok(LinkEvent::NoChange)
}

/// Everything a live interface has.
pub struct Live {
    pub sim: S,
    pub ctrl: Ctrl,
    pub pci: ConfigBytes,
    pub tx: Tx,
    pub rx: RxQ,
    pub bufs: Vec<Dma>,
}

impl Live {
    /// Inject `bytes` from the wire and consume what the ring delivers.
    pub fn inject(&mut self, bytes: &[u8]) -> Option<Rx> {
        let ok = self.sim.with_device(|m, bus| m.inject_frame(bus, bytes));
        assert!(ok, "model refused the frame");
        self.sim.tick();
        self.rx.receive(&self.sim)
    }

    /// The bytes of a received frame (as delivered: without the FCS
    /// unless `rx_fcs`).
    pub fn rx_bytes(&self, r: &Rx) -> Vec<u8> {
        let len = match r.verdict {
            r8169::RxVerdict::Deliver { len, .. } => usize::from(len),
            other => panic!("not delivered: {other:?}"),
        };
        let addr = self.rx.addr_at(r.slot);
        let buf = self
            .bufs
            .iter()
            .find(|b| b.bus_addr() == addr)
            .expect("slot maps to a buffer");
        let mut v = vec![0u8; len];
        buf.read_bytes(0, &mut v);
        v
    }

    /// Re-post the buffer of `r`'s slot.
    pub fn repost(&mut self, r: &Rx) {
        let addr = self.rx.addr_at(r.slot);
        self.rx.post(&self.sim, r.slot, addr);
    }

    /// Copy `bytes` into fresh DMA and transmit it as one segment.
    pub fn transmit(&mut self, bytes: &[u8], opts: TxOpts) -> (Dma, TxHandle) {
        transmit(&self.sim, &mut self.tx, bytes, opts)
    }
}

/// Bring `cfg`'s chip all the way to a live link.
pub fn live(cfg: ModelConfig) -> Live {
    let (sim, mut ctrl, pci) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize);
    open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None).expect("up");
    let ev = wait_link(&sim, &mut ctrl).expect("link");
    assert!(
        matches!(ev, LinkEvent::Up { .. }),
        "link did not come up: {ev:?}"
    );
    Live {
        sim,
        ctrl,
        pci,
        tx,
        rx,
        bufs,
    }
}

/// An Ethernet frame: `dst`, `src`, `ethertype`, then `payload`.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; 14 + payload.len()];
    let n = write(&mut f, MacAddr(dst), MacAddr(src), ethertype, payload).expect("fits");
    f.truncate(n);
    f
}

/// A frame of `len` bytes addressed to us with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(MAC, PEER, 0x88b5, &payload)
}

/// A minimal IPv4/`proto` frame of `len` bytes to us.
pub fn ipv4_frame(proto: u8, len: usize) -> Vec<u8> {
    let mut p = vec![0u8; len.saturating_sub(14).max(20)];
    p[0] = 0x45;
    p[9] = proto;
    frame(MAC, PEER, ETH_P_IP, &p)
}

/// Copy `bytes` into fresh DMA and transmit it as one segment.
pub fn transmit(sim: &S, tx: &mut Tx, bytes: &[u8], opts: TxOpts) -> (Dma, TxHandle) {
    let mut buf = sim.alloc(bytes.len().max(64), 64);
    buf.write_bytes(0, bytes);
    let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), opts)
        .expect("transmit");
    (buf, h)
}

/// A new-format firmware blob around `actions` (`struct fw_info`: zero
/// magic, version, `fw_start`, `fw_len`, checksum byte making the file sum
/// to zero).
pub fn fw_blob(version: &str, actions: &[u32]) -> Vec<u8> {
    let info = 4 + 32 + 4 + 4 + 1;
    let mut v = vec![0u8; info];
    for (i, b) in version.bytes().take(31).enumerate() {
        v[4 + i] = b;
    }
    v[36..40].copy_from_slice(&(info as u32).to_le_bytes());
    v[40..44].copy_from_slice(&(actions.len() as u32).to_le_bytes());
    for a in actions {
        v.extend_from_slice(&a.to_le_bytes());
    }
    let sum = v.iter().fold(0u8, |a, b| a.wrapping_add(*b));
    v[44] = v[44].wrapping_sub(sum);
    v
}
