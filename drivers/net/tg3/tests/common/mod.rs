//! Shared scaffolding: a simulated BCM5720/5761/5751, a controller
//! attached through Linux's defaults, bring-up, rings and frames.
#![allow(dead_code, unreachable_pub)]

use eth::MacAddr;
use eth::frame::{ETH_P_IP, write};
use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{PciKey, Window};
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};
use tg3::chip::Class;
use tg3::ctrl::{Config, Controller, Timeouts};
use tg3::rx::RxQueue;
use tg3::status::StatusBlock;
use tg3::tx::TxQueue;
use tg3::{Error, IrqHandle, Rx, RxVerdict};
use tg3_model::{APE_BASE, Chip, ConfigSpace, ModelConfig, Tg3Model};

pub type S = Sim<Tg3Model>;
pub type Mm = Window<SimMmio<Tg3Model>>;
pub type Ctrl = Controller<Mm>;
pub type Dma = SimDma<Tg3Model>;
pub type Tx = TxQueue<Dma, Mm>;
pub type RxQ = RxQueue<Dma, Mm>;
pub type Sb = StatusBlock<Dma>;

/// The model's station address.
pub const MAC: [u8; 6] = [0x00, 0x10, 0x18, 0xab, 0xcd, 0x01];
/// A peer.
pub const PEER: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];
/// Receive buffer size the caller maps (`TG3_RX_STD_MAP_SZ`).
pub const BUF: usize = tg3::wire::rx::RX_STD_MAP_SZ as usize;
/// Buffers posted in tests.
pub const PENDING: u32 = 32;

/// Linux's bounds with the long ones cut short, for tests that time out.
pub fn fast() -> Timeouts {
    Timeouts {
        bootcode: Bound::new(ms(20), us(10)),
        nvram_lock: Bound::new(ms(2), us(20)),
        stop_block: Bound::new(ms(2), us(100)),
        ..Timeouts::LINUX
    }
}

pub fn model(chip: Chip) -> ModelConfig {
    ModelConfig {
        chip,
        ..ModelConfig::default()
    }
}

pub fn bar0(sim: &S) -> Mm {
    Window::new(sim.mmio(), 0)
}

pub fn bar2(sim: &S) -> Mm {
    Window::new(sim.mmio(), APE_BASE)
}

/// The configuration Linux's table gives the model's function.
pub fn config_for(sim: &S) -> Config {
    let pci = ConfigSpace(sim);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in tg3_pci_tbl");
    c.rx_pending = PENDING;
    c
}

/// A simulation and an attached controller.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let config = config_for(&sim);
    let ctrl = world_with(&sim, config);
    (sim, ctrl)
}

#[allow(clippy::large_types_passed_by_value)] // D7.6: `world_with` takes the configuration by value
pub fn world_with(sim: &S, config: Config) -> Ctrl {
    Controller::new(bar0(sim), Some(bar2(sim)), config).expect("controller attaches")
}

/// `tg3_init_one()`'s hardware half: configuration space, probe, the
/// address. Returns it.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> [u8; 6] {
    let pci = ConfigSpace(sim);
    ctrl.init_pci(&pci).expect("init_pci");
    sim.run(ctrl.probe(sim, &pci)).expect("probe");
    let mac = sim
        .run(ctrl.read_mac_addr(sim))
        .expect("mac read")
        .expect("valid mac");
    ctrl.set_mac_addr(mac);
    mac
}

/// Rings and the status block for `ctrl`, over fresh DMA: a statistics
/// block on a part before the 5705, the jumbo ring at a jumbo MTU.
pub fn rings(sim: &S, ctrl: &Ctrl) -> (Sb, Tx, RxQ) {
    rings_for(sim, ctrl)
}

/// [`rings`] over any register handle.
pub fn rings_for<M: hw::Mmio + Clone>(
    sim: &S,
    ctrl: &Controller<M>,
) -> (Sb, TxQueue<Dma, M>, RxQueue<Dma, M>) {
    let mut sb = StatusBlock::new(sim.alloc(0x50, 64)).expect("status block");
    if !ctrl.chip().has(Class::PLUS_5705) {
        sb = sb
            .with_stats(sim.alloc(tg3::wire::stats::HW_STATS_SIZE, 64))
            .expect("stats block");
    }
    let tx = ctrl.tx_queue(sim.alloc(Tx::BYTES, 64)).expect("tx ring");
    let r = ctrl.chip().rings;
    let std = sim.alloc(RxQ::std_bytes(r.std), 64);
    let ret = sim.alloc(RxQ::ret_bytes(r.ret), 64);
    let rx = if ctrl.jumbo_ring() {
        ctrl.rx_queue_jumbo(std, sim.alloc(RxQ::jumbo_bytes(r.jumbo), 64), ret)
    } else {
        ctrl.rx_queue(std, ret)
    }
    .expect("rx rings");
    (sb, tx, rx)
}

pub fn rx_buffers(sim: &S, n: u32) -> Vec<Dma> {
    rx_buffers_of(sim, n, BUF)
}

pub fn rx_buffers_of(sim: &S, n: u32, size: usize) -> Vec<Dma> {
    (0..n).map(|_| sim.alloc(size, 64)).collect()
}

/// Jumbo buffers posted in tests.
pub const JUMBO_PENDING: u32 = 16;

/// Everything a live interface has.
pub struct Live {
    pub sim: S,
    pub ctrl: Ctrl,
    pub sb: Sb,
    pub tx: Tx,
    pub rx: RxQ,
    pub bufs: Vec<Dma>,
    pub jbufs: Vec<Dma>,
    pub irq: IrqHandle<Mm>,
}

/// Bring up, open, and wait for the link.
pub fn live(cfg: ModelConfig) -> Live {
    live_mtu(cfg, 1500)
}

/// [`live`] at `mtu`.
pub fn live_mtu(cfg: ModelConfig, mtu: u32) -> Live {
    live_with(cfg, |c| c.mtu = mtu, None)
}

/// A firmware image for the controller and the model: the same bytes.
pub fn firmware(need: tg3::wire::fw::Need, words: u32) -> &'static [u8] {
    Box::leak(tg3_model::synthetic_firmware(need, words).into_boxed_slice())
}

/// [`live`] with the configuration adjusted by `tune` and, when given, the
/// caller's firmware image handed to the controller.
pub fn live_with(
    cfg: ModelConfig,
    tune: impl FnOnce(&mut Config),
    fw: Option<&'static [u8]>,
) -> Live {
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let mut config = config_for(&sim);
    config.rx_jumbo_pending = JUMBO_PENDING;
    tune(&mut config);
    let mut ctrl = world_with(&sim, config);
    if let Some(fw) = fw {
        ctrl = ctrl.with_firmware(fw);
    }
    bring_up(&sim, &mut ctrl);
    let (mut sb, mut tx, mut rx) = rings(&sim, &ctrl);
    let bufs = rx_buffers_of(&sim, PENDING, ctrl.rx_std_map_size() as usize);
    assert_eq!(rx.fill(bufs.iter().map(DmaBuffer::bus_addr)), PENDING);
    let jbufs = if ctrl.jumbo_ring() {
        rx_buffers_of(&sim, JUMBO_PENDING, tg3::wire::rx::RX_JMB_MAP_SZ as usize)
    } else {
        Vec::new()
    };
    assert_eq!(
        rx.fill_jumbo(jbufs.iter().map(DmaBuffer::bus_addr)),
        jbufs.len() as u32
    );
    let pci = ConfigSpace(&sim);
    sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .expect("up");
    let irq = ctrl.irq_handle();
    let mut l = Live {
        sim,
        ctrl,
        sb,
        tx,
        rx,
        bufs,
        jbufs,
        irq,
    };
    l.wait_link().expect("link");
    l
}

impl Live {
    pub fn pci(&self) -> ConfigSpace<'_> {
        ConfigSpace(&self.sim)
    }

    /// Run the poll loop's link half every 50 ms of virtual time until the
    /// link is up (or 5 s): on `SD_STATUS_LINK_CHG`, acknowledge it and
    /// run `check_link` in the control context (`tg3_poll_link()`); once a
    /// second the timer's `poll_link`.
    pub fn wait_link(&mut self) -> Result<bool, Error> {
        for i in 0..100 {
            if i % 20 == 19 {
                let pci = ConfigSpace(&self.sim);
                self.sim.run(self.ctrl.poll_link(&self.sim, &pci))?;
            }
            if self.ctrl.link().up {
                return Ok(true);
            }
            self.sim.advance(ms(50));
            self.sim.tick();
            let s = self.sb.read(&self.sim);
            if s.link_changed() {
                self.sb.ack_link_change(&self.sim);
                let pci = ConfigSpace(&self.sim);
                self.sim.run(self.ctrl.check_link(&self.sim, &pci))?;
            }
            self.irq.enable(s.tag);
        }
        Ok(self.ctrl.link().up)
    }

    /// Inject a frame and take what the return ring delivers.
    pub fn inject(&mut self, bytes: &[u8]) -> Option<Rx> {
        let ok = self.sim.with_device(|m, cx| m.inject_frame(cx, bytes));
        assert!(ok, "model refused the frame");
        let s = self.sb.read(&self.sim);
        self.rx.receive(&self.sim, s.rx_producer)
    }

    /// The bytes of a delivered frame (synced for the CPU).
    pub fn rx_bytes(&self, r: &Rx) -> Vec<u8> {
        let Rx::Frame { addr, verdict, .. } = *r else {
            panic!("not a frame: {r:?}");
        };
        let RxVerdict::Deliver { len, .. } = verdict else {
            panic!("not delivered: {verdict:?}");
        };
        let buf = self.buf_at(addr);
        let mut v = vec![0u8; usize::from(len)];
        buf.sync_for_cpu(0, v.len());
        buf.read_bytes(0, &mut v);
        v
    }

    pub fn buf_at(&self, addr: hw::BusAddr) -> &Dma {
        self.bufs
            .iter()
            .chain(self.jbufs.iter())
            .find(|b| b.bus_addr() == addr)
            .expect("address is one of ours")
    }

    /// Post the buffer of `r` again (on its ring) and publish.
    pub fn repost(&mut self, r: &Rx) {
        let Rx::Frame { addr, ring, .. } = *r else {
            return;
        };
        match ring {
            tg3::RxRing::Std => {
                self.rx.post(&self.sim, addr).expect("ring has room");
            }
            tg3::RxRing::Jumbo => {
                self.rx.post_jumbo(addr).expect("ring has room");
            }
        }
        self.rx.finish(&self.sim);
    }
}

/// An IPv4/UDP frame to us of `len` bytes.
pub fn test_frame(len: usize) -> Vec<u8> {
    let len = len.max(60);
    let payload: Vec<u8> = (14..len).map(|i| i as u8).collect();
    let mut f = vec![0u8; len];
    write(&mut f, MacAddr(MAC), MacAddr(PEER), ETH_P_IP, &payload).expect("fits");
    f
}

/// A frame with a valid IPv4 header (UDP).
pub fn udp_frame(payload: usize) -> Vec<u8> {
    let mut out = vec![0u8; 14 + 20 + 8 + payload];
    let a = eth::ip::Ipv4Addrs {
        src_mac: MacAddr(PEER),
        dst_mac: MacAddr(MAC),
        src: [10, 0, 0, 2],
        dst: [10, 0, 0, 1],
    };
    let data: Vec<u8> = (0..payload).map(|i| i as u8).collect();
    let n = eth::ip::udp_frame(&mut out, a, 5000, 6000, &data).expect("fits");
    out.truncate(n);
    out
}
