//! Shared scaffolding for the scenario tests: a simulated DISPI display
//! (MMIO BAR or I/O ports), a controller attached to it, and bring-up.
#![allow(dead_code, unreachable_pub)]

use pure_bochs::pure_fb::Surface;
use pure_bochs::{Config, Controller, MmioTransport, PciId, PortTransport};
use pure_bochs_model::{BochsModel, Interface, ModelConfig};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<BochsModel>;
pub type Mmio = Controller<MmioTransport<SimMmio<BochsModel>>>;
pub type Ports = Controller<PortTransport<SimMmio<BochsModel>>>;

/// QEMU's id and subsystem for `-device VGA` / `bochs-display`.
pub const QEMU_ID: PciId = PciId::new(0x1234, 0x1111);
pub const QEMU_SUB: PciId = PciId::new(0x1af4, 0x1100);
/// QEMU's MMIO BAR size.
pub const MMIO_BAR: u64 = 0x1000;

/// The configuration Linux would bind for a model built from `cfg`:
/// revision 2 when it has the extensions, BAR0 the VRAM size.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let rev = if cfg.qext { 2 } else { 1 };
    let mmio = if cfg.interface == Interface::Mmio {
        MMIO_BAR
    } else {
        0
    };
    Config::for_pci(QEMU_ID, QEMU_SUB, rev)
        .unwrap()
        .with_bars(cfg.vram as u64, mmio)
}

/// A simulation of `cfg` and a controller over its MMIO BAR.
pub fn world(cfg: ModelConfig) -> (S, Mmio) {
    let c = config_for(&cfg);
    world_with(cfg, c)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Mmio) {
    let sim = Sim::new(BochsModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(MmioTransport::new(sim.mmio()), config).expect("attach");
    (sim, ctrl)
}

/// A simulation of `cfg` (an I/O-port model) and a controller over ports.
pub fn port_world(cfg: ModelConfig) -> (S, Ports) {
    let c = config_for(&cfg);
    let sim = Sim::new(BochsModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(PortTransport::new(sim.mmio()), c).expect("attach");
    (sim, ctrl)
}

/// Probe, set `w` x `h`, `XRGB8888`, unblank.
pub fn bring_up(sim: &S, ctrl: &mut Mmio, w: u16, h: u16) {
    ctrl.probe(sim).expect("probe");
    ctrl.set_mode(w, h).expect("set_mode");
    ctrl.set_format(pure_bochs::pure_fb::fourcc::DRM_FORMAT_XRGB8888)
        .expect("set_format");
    ctrl.blank(false);
}

/// Run `f` with the model's VRAM as the controller's scanout surface.
pub fn with_scanout<T: pure_bochs::Transport, R>(
    sim: &S,
    ctrl: &Controller<T>,
    f: impl FnOnce(&mut Surface<'_>) -> R,
) -> R {
    let g = ctrl.scanout_geometry().expect("a mode is set");
    sim.with_device(|m, _| {
        let mut s = Surface::new(m.vram_mut(), g).expect("VRAM holds the mode");
        f(&mut s)
    })
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
