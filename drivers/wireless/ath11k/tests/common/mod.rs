#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]
//! Shared scaffolding: a simulated chip behind the controller, the
//! firmware image in DMA memory, the pipes and QMI link over fresh
//! buffers, the one set of shortened bounds, and the bring-up.
#![allow(dead_code, unreachable_pub)]

use ath11k::ce::ring_bytes;
use ath11k::ctrl::{Config, Controller, Timeouts};
use ath11k::hal::CeRing;
use ath11k::htc::Htc;
use ath11k::link::Link;
use ath11k::mhi_cfg;
use ath11k::qmi_link::{QmiLink, SLOT};
use ath11k_model::{Ath11kModel, ModelConfig, pci_config, with_image};
use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{DmaBuffer, PciKey, Segment};
use mhi::host::{CMD_ELEMENTS, CtxLayout};
use mhi::image::{Bhie, Image};
use mhi::ring::{ring_align, ring_bytes as mhi_ring_bytes};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Ath11kModel>;
pub type Dma = SimDma<Ath11kModel>;
pub type Ctrl = Controller<SimMmio<Ath11kModel>, Dma, 2>;

/// The firmware file's length in the tests (shorter than `SZ_512K`, so the
/// whole file is the SBL and the BHIe image, as Linux sends it).
pub const FW_LEN: usize = 3000;

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    let b = |l| Bound::new(l, us(50));
    Timeouts {
        qmi: b(ms(20)),
        fw_ready: b(ms(20)),
        htc_ready: b(ms(20)),
        htc_connect: b(ms(10)),
        wmi_event: b(ms(20)),
        wmi_send: b(ms(10)),
        ..Timeouts::LINUX
    }
}

/// `Config::for_pci` for the model's id, with [`fast`] bounds and fast
/// MHI bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in the id table");
    c.timeouts = fast();
    c.mhi.timeouts = mhi::host::Timeouts::from_ms(50, None);
    c
}

/// The model for `rev`, expecting [`image`].
pub fn model(rev: ath11k::quirks::HwRev) -> ModelConfig {
    let mut m = with_image(
        ModelConfig::for_rev(rev),
        &ath11k_model::image(FW_LEN),
        mhi_cfg::SZ_512K as usize,
    );
    m.mhi.rddm = true;
    m
}

/// A simulation around a model built from `cfg`, the controller attached
/// (nothing touched).
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let config = config_for(&cfg);
    world_with(cfg, config)
}

#[allow(clippy::large_types_passed_by_value)]
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(Ath11kModel::new(cfg), DMA_BASE);
    let ctrl = attach(&sim, config);
    (sim, ctrl)
}

pub fn attach(sim: &S, config: Config) -> Ctrl {
    let c = config.mhi.controller;
    let ctx = sim.alloc(CtxLayout::of(c).len, 64);
    let cmd = sim.alloc(mhi_ring_bytes(CMD_ELEMENTS), ring_align(CMD_ELEMENTS));
    let ers = core::array::from_fn(|i| {
        let n = c.events[i].num_elements;
        sim.alloc(mhi_ring_bytes(n), ring_align(n))
    });
    Controller::new(sim.mmio(), ctx, cmd, ers, config).expect("attaches")
}

/// The firmware in DMA memory: the SBL buffer, the BHIe segment, the
/// vector table.
pub struct Fw {
    pub sbl: Dma,
    pub seg: Dma,
    pub vector: Dma,
    pub segments: [Segment; 1],
}

impl Fw {
    pub fn load(sim: &S) -> Self {
        let fw = ath11k_model::image(FW_LEN);
        let mut sbl = sim.alloc(FW_LEN, 4096);
        sbl.write_bytes(0, &fw);
        sbl.sync_for_device(0, FW_LEN);
        let mut seg = sim.alloc(FW_LEN, 4096);
        seg.write_bytes(0, &fw);
        seg.sync_for_device(0, FW_LEN);
        let segments = [Segment::new(seg.bus_addr(), FW_LEN as u32)];
        Self {
            sbl,
            seg,
            vector: sim.alloc(16, 64),
            segments,
        }
    }

    pub fn image(&mut self) -> Image<'_, Dma> {
        Image {
            sbl: Some(Segment::new(self.sbl.bus_addr(), FW_LEN as u32)),
            amss: Some(Bhie {
                segments: &self.segments,
                vector: &mut self.vector,
            }),
        }
    }
}

/// The QMI link over fresh buffers.
pub fn qmi_link(sim: &S, ctrl: &Ctrl) -> QmiLink<Dma> {
    let t = ctrl.config().mhi.controller;
    let n = t.channel(mhi_cfg::IPCR_UL).unwrap().num_elements;
    let ring = || sim.alloc(mhi_ring_bytes(n), ring_align(n));
    let pool = || sim.alloc(SLOT * n as usize, 64);
    QmiLink::new(
        t,
        ring(),
        ring(),
        pool(),
        pool(),
        SLOT,
        ctrl.chip().unwrap().qmi_service_ins_id,
    )
    .unwrap()
}

/// Every CE pipe of the chip over fresh buffers, in a link.
pub fn link(sim: &S, ctrl: &mut Ctrl) -> Link<Dma> {
    let chip = ctrl.chip().unwrap();
    let mut l = Link::new(Htc::new(chip, 1).unwrap());
    for (ce, a) in chip.host_ce.iter().enumerate() {
        let ce = ce as u8;
        if a.src_nentries != 0 {
            let n = a.src_nentries.next_power_of_two();
            let ring = sim.alloc(ring_bytes(CeRing::Src, n), 8);
            let staging = (sim.alloc(n as usize * 2048, 8), 2048);
            l.add_tx(ctrl.tx_pipe(sim, ce, ring, Some(staging)).unwrap());
        }
        if a.dest_nentries != 0 {
            let n = a.dest_nentries.next_power_of_two();
            let dst = sim.alloc(ring_bytes(CeRing::Dst, n), 8);
            let st = sim.alloc(ring_bytes(CeRing::Status, n), 8);
            let pool = sim.alloc(n as usize * a.src_sz_max as usize, 8);
            l.add_rx(ctrl.rx_pipe(sim, ce, dst, st, pool).unwrap());
        }
    }
    l
}

/// Identify, power up to mission mode, QMI to `FW_READY`.
pub fn boot(sim: &S, ctrl: &mut Ctrl, fw: &mut Fw) -> QmiLink<Dma> {
    let mc = sim.with_device(|d, _| d.config().clone());
    let pci = pci_config(&mc);
    ctrl.init_pci(&pci);
    ctrl.identify(sim).expect("identify");
    sim.run(ctrl.power_up(sim, &mut fw.image()))
        .expect("power up");
    let mut q = qmi_link(sim, ctrl);
    let mut scratch = vec![0u8; 2 * SLOT];
    sim.run(ctrl.qmi_bring_up(sim, &mut q, &mut scratch))
        .expect("qmi");
    q
}

/// Boot, then the pipes, HTC and WMI up. Returns the QMI link, the CE
/// link and the WMI endpoint.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, fw: &mut Fw) -> (QmiLink<Dma>, Link<Dma>, u8) {
    let q = boot(sim, ctrl, fw);
    let mut l = link(sim, ctrl);
    let mut buf = vec![0u8; 4096];
    let eid = sim
        .run(ctrl.htc_bring_up(sim, &mut l, &mut buf))
        .expect("htc");
    let mut ignore = |_: ath11k::Rx, _: &[u8]| {};
    sim.run(ctrl.wmi_init(sim, &mut l, eid, &[], &mut buf, &mut ignore))
        .expect("wmi init");
    (q, l, eid)
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
