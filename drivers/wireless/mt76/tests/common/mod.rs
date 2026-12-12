//! Shared scaffolding for the scenario tests: a simulated chip behind the
//! driver, the configuration Linux would pick for it, small ring
//! geometry, firmware files the model accepts, and the one set of
//! shortened bounds the fault tests run with.
#![allow(dead_code, unreachable_pub)]

use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{DmaBuffer, PciKey, Segment};
use mt76::ctrl::{Config, Controller, Firmware, Geometry, McuBuffers, Timeouts};
use mt76::queue::{RxRing, TxRing};
use mt76_model::{ModelConfig, Mt76Model, firmware_files, pci_config};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Mt76Model>;
pub type M = SimMmio<Mt76Model>;
pub type D = SimDma<Mt76Model>;
pub type Ctrl = Controller<M, D>;
pub type Tx = TxRing<M, D>;
pub type Rx = RxRing<M, D>;

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    let b = |l| Bound::new(l, us(50));
    Timeouts {
        fw_own: b(ms(2)),
        drv_own: b(ms(2)),
        aspm_settle: us(100),
        driver_own: b(ms(5)),
        wfsys_hold: ms(1),
        wfsys_init: b(ms(10)),
        dma_idle: b(ms(2)),
        mcu_power_on: b(ms(5)),
        n9_ready: b(ms(20)),
        mcu: b(ms(5)),
        mcu_ring: b(ms(2)),
        presence: ms(1),
    }
}

/// Small rings: the MCU channel's buffers stay a few hundred KiB.
pub const GEOMETRY: Geometry = Geometry {
    wm: 16,
    wm_slot: 2048,
    fwdl: 8,
    fwdl_slot: 4096,
    events: 8,
    wa_events: 16,
    event_buf: 2048,
};
/// Data ring sizes.
pub const TX_COUNT: u32 = 64;
pub const RX_COUNT: u32 = 32;
pub const RX_BUF: u32 = 2048;

/// The configuration `Config::for_pci` picks for the model's id, with
/// [`fast`] bounds and [`GEOMETRY`].
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in mt7921_pci_device_table");
    c.timeouts = fast();
    c.geometry = GEOMETRY;
    c
}

/// The MCU channel's buffers for `g`.
pub fn mcu_buffers(sim: &S, geometry: &Geometry, wa: bool) -> McuBuffers<D> {
    let sz = geometry.sizes();
    McuBuffers {
        wm_ring: sim.alloc(sz[0], 16),
        wm_msgs: sim.alloc(sz[1], 16),
        fwdl_ring: sim.alloc(sz[2], 16),
        fwdl_msgs: sim.alloc(sz[3], 16),
        event_ring: sim.alloc(sz[4], 16),
        event_bufs: sim.alloc(sz[5], 16),
        wa_events: wa.then(|| (sim.alloc(sz[6], 16), sim.alloc(sz[7], 16))),
    }
}

/// Everything a test drives.
pub struct World {
    pub sim: S,
    pub ctrl: Ctrl,
    pub tx: Tx,
    pub rx: Rx,
    /// The receive buffers, one per descriptor slot.
    pub rx_bufs: D,
    /// `(patch, ram)`.
    pub fw: (Vec<u8>, Vec<u8>),
}

impl World {
    /// The firmware files as the driver takes them.
    pub fn firmware(&self) -> Firmware<'_> {
        Firmware {
            patch: &self.fw.0,
            ram: &self.fw.1,
        }
    }

    /// Post every receive buffer (slot `i` gets buffer `i`) and kick.
    pub fn post_rx(&mut self) {
        loop {
            let slot = self.rx.state().tail;
            let seg = Segment::new(
                self.rx_bufs.bus_addr_at(slot as usize * RX_BUF as usize),
                RX_BUF,
            );
            match self.rx.post(seg).unwrap() {
                Some(_) => {}
                None => break,
            }
        }
        self.rx.kick(&self.sim);
    }

    /// A frame of `parts` in fresh DMA memory, synced for the device.
    pub fn frame(&self, parts: &[&[u8]]) -> (Vec<D>, Vec<Segment>) {
        let mut bufs = Vec::new();
        let mut segs = Vec::new();
        for p in parts {
            let mut b = self.sim.alloc(p.len().max(4), 4);
            b.write_bytes(0, p);
            b.sync_for_device(0, p.len());
            segs.push(Segment::new(b.bus_addr(), p.len() as u32));
            bufs.push(b);
        }
        (bufs, segs)
    }

    /// Read `len` bytes of receive buffer `slot` (synced for the CPU).
    pub fn rx_bytes(&self, slot: u32, len: usize) -> Vec<u8> {
        let off = slot as usize * RX_BUF as usize;
        self.rx_bufs.sync_for_cpu(off, len);
        let mut v = vec![0u8; len];
        self.rx_bufs.read_bytes(off, &mut v);
        v
    }
}

/// A simulation around a model built from `cfg`, the controller attached
/// (nothing touched) with `init_pci` run, and the data rings built.
pub fn world(cfg: ModelConfig) -> World {
    let config = config_for(&cfg);
    world_with(cfg, &config)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> World {
    let config = *config;
    let pci = pci_config(&cfg);
    let sim = Sim::new(Mt76Model::new(cfg), DMA_BASE);
    let wa = config.chip.layout.rx_mcu_wa.is_some();
    let bufs = mcu_buffers(&sim, &config.geometry, wa);
    let ctrl = Controller::new(sim.mmio(), bufs, config).expect("attach");
    ctrl.init_pci(&pci);
    let l = config.chip.layout;
    let tx = TxRing::new(
        sim.alloc(TX_COUNT as usize * 16, 16),
        sim.mmio(),
        l.tx_data.regs(),
        TX_COUNT,
    )
    .unwrap();
    let rx = RxRing::new(
        sim.alloc(RX_COUNT as usize * 16, 16),
        sim.mmio(),
        l.rx_data.regs(),
        RX_COUNT,
    )
    .unwrap();
    let rx_bufs = sim.alloc(RX_COUNT as usize * RX_BUF as usize, 16);
    World {
        sim,
        ctrl,
        tx,
        rx,
        rx_bufs,
        fw: firmware_files(),
    }
}

/// `start()` through `FW_N9_RDY`, then every receive buffer posted.
pub fn bring_up(w: &mut World) {
    let fw = Firmware {
        patch: &w.fw.0,
        ram: &w.fw.1,
    };
    w.sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, &fw))
        .expect("mt76 start");
    w.post_rx();
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
