//! Shared scaffolding for the scenario tests: a simulated DSP behind the
//! driver, the configuration Linux would pick for it, the code loader's
//! memory, and the one set of shortened bounds the fault tests run with.
#![allow(dead_code, unreachable_pub)]

use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{PciKey, Window};
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use sof::{ChipInfo, CodeLoader, Config, Controller, Image, ImageKind, IpcType, Timeouts};
use sof_model::{DSP_BAR, ModelConfig, SofModel, firmware_file, payload, pci_config};

pub type S = Sim<SofModel>;
pub type Bar = Window<SimMmio<SofModel>>;
pub type Ctrl = Controller<Bar>;
pub type Dma = SimDma<SofModel>;

/// Linux's bounds, shortened where a fault test would otherwise wait
/// seconds of virtual time (the ROM init bound is the chip's).
pub fn fast() -> Timeouts {
    Timeouts {
        link_reset: Bound::new(ms(2), us(10)),
        core: Bound::new(ms(2), us(10)),
        core_down: Bound::new(ms(2), us(10)),
        rom_ack: Bound::new(ms(5), us(20)),
        rom_init_poll: us(20),
        fw_entered: Bound::new(ms(10), us(20)),
        fw_ready: Bound::new(ms(10), us(20)),
        ipc: Bound::new(ms(5), us(10)),
        ..Timeouts::LINUX
    }
}

/// The configuration `Config::for_pci` picks for the model's id, speaking
/// the model's IPC, with [`fast`] bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci))
        .expect("in the SOF tables")
        .with_ipc(cfg.ipc);
    c.timeouts = fast();
    c
}

/// A simulation around a model built from `cfg`, its configuration
/// space, and the controller attached (nothing touched).
pub fn world(cfg: ModelConfig) -> (S, Ctrl, ConfigBytes) {
    let config = config_for(&cfg);
    world_with(cfg, &config)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl, ConfigBytes) {
    let pci = pci_config(&cfg);
    let sim = Sim::new(SofModel::new(cfg), DMA_BASE);
    let ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), DSP_BAR),
        *config,
    );
    (sim, ctrl, pci)
}

/// The code loader's memory: a 4 KiB BDL and a 64 KiB image buffer, plus
/// the ICCMAX pair on chips that boot with it.
pub fn loader(sim: &S, chip: &ChipInfo) -> CodeLoader<Dma> {
    let l = CodeLoader::new(sim.alloc(4096, 128), sim.alloc(0x1_0000, 4096)).unwrap();
    if chip.iccmax {
        l.with_iccmax(sim.alloc(4096, 128), sim.alloc(4096, 4096))
            .unwrap()
    } else {
        l
    }
}

/// The firmware file the model's ROM accepts, `len` bytes of payload.
pub fn file(cfg: &ModelConfig, len: usize) -> Vec<u8> {
    firmware_file(cfg, &payload(len))
}

/// Parse `file` as the configured IPC's image.
pub fn image<'a>(ctrl: &Ctrl, file: &'a [u8]) -> Image<'a> {
    let kind = match ctrl.config().ipc {
        IpcType::Ipc3 => ImageKind::Ipc3,
        IpcType::Ipc4 => ImageKind::Ipc4,
    };
    Image::parse(file, kind, ctrl.chip().man4_fw_hdr_offset).expect("image parses")
}

/// `init_pci`, probe, boot: the whole bring-up.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, pci: &ConfigBytes) -> CodeLoader<Dma> {
    let cfg = sim.with_device(|m, _| m.config().clone());
    let f = file(&cfg, 0x2000);
    let img = image(ctrl, &f);
    let mut l = loader(sim, ctrl.chip());
    ctrl.init_pci(pci);
    sim.run(ctrl.probe(sim, pci)).expect("probe");
    sim.run(ctrl.boot(sim, pci, &mut l, &img)).expect("boot");
    l
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

/// The values written to `offset`, in order.
pub fn wr(t: &[sim::Access], offset: usize) -> Vec<u64> {
    sim::trace::writes(t, offset)
        .into_iter()
        .map(|(_, v)| v)
        .collect()
}
