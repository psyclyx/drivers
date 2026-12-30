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
use ath11k::qmi_link::{QmiLink, SCRATCH, SLOT};
use ath11k::{FwFiles, FwMem};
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

/// What the QMI boot needs from the host: `board-2.bin` (built for the
/// model's board), calibration data, `m3.bin` in DMA memory, and the
/// firmware-memory pool (two buffers: 2 MiB and 1 MiB).
pub struct Files {
    pub board2: Vec<u8>,
    pub caldata: Option<Vec<u8>>,
    pub qdss: Option<Vec<u8>>,
    pub m3: Dma,
    pub m3_len: usize,
    pub mem: FwMem<Dma, 2>,
}

impl Files {
    pub fn for_model(sim: &S) -> Self {
        let mc = sim.with_device(|d, _| d.config().clone());
        Self::with_pool(
            sim,
            [sim.alloc(2 << 20, 1 << 16), sim.alloc(1 << 20, 1 << 16)],
            &mc,
        )
    }

    pub fn with_pool(sim: &S, pool: [Dma; 2], mc: &ath11k_model::ModelConfig) -> Self {
        let m3_bytes = &mc.expect.m3;
        let mut m3 = sim.alloc(m3_bytes.len(), 4096);
        m3.write_bytes(0, m3_bytes);
        m3.sync_for_device(0, m3_bytes.len());
        let mut mem = FwMem::new(pool);
        if let Some(aux) = &mc.expect.aux_uc {
            let mut b = sim.alloc(aux.len(), 4096);
            b.write_bytes(0, aux);
            b.sync_for_device(0, aux.len());
            mem = mem.with_aux_uc(b, aux.len());
        }
        Self {
            board2: mc.board2(""),
            caldata: mc.expect.caldata.clone(),
            qdss: None,
            m3_len: m3_bytes.len(),
            m3,
            mem,
        }
    }

    pub fn fw(&mut self) -> FwFiles<'_, Dma, 2> {
        FwFiles {
            board2: Some(&self.board2),
            board: None,
            regdb: None,
            caldata: self.caldata.as_deref(),
            qdss: self.qdss.as_deref(),
            variant: "",
            m3: Some((&self.m3, self.m3_len)),
            mem: &mut self.mem,
            pmu: None,
        }
    }
}

/// The firmware in DMA memory: the SBL buffer, the BHIe segment, the
/// vector table; and the files the QMI boot hands over.
pub struct Fw {
    pub sbl: Dma,
    pub seg: Dma,
    pub vector: Dma,
    pub segments: [Segment; 1],
    pub files: Files,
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
            files: Files::for_model(sim),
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

/// Identify, power up to mission mode, the QMI boot to a running firmware.
pub fn boot(sim: &S, ctrl: &mut Ctrl, fw: &mut Fw) -> QmiLink<Dma> {
    let mc = sim.with_device(|d, _| d.config().clone());
    let pci = pci_config(&mc);
    ctrl.init_pci(&pci);
    ctrl.identify(sim).expect("identify");
    sim.run(ctrl.power_up(sim, &mut fw.image()))
        .expect("power up");
    let mut q = qmi_link(sim, ctrl);
    let mut scratch = vec![0u8; SCRATCH];
    sim.run(ctrl.qmi_bring_up(sim, &mut q, &mut fw.files.fw(), &mut scratch))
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
