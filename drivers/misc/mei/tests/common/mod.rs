//! Shared scaffolding for the scenario tests: a simulated ME behind the
//! driver, the configuration Linux would pick for it, and the one set of
//! shortened bounds the fault tests run with.
#![allow(dead_code, unreachable_pub)]

use hw::PciKey;
use hw::time::{ms, us};
use hw::wait::Bound;
use mei::ctrl::{Config, Controller, Timeouts};
use mei::{Inbound, Version};
use mei_model::{MeiModel, ModelConfig, pci_config};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<MeiModel>;
pub type Ctrl = Controller<SimMmio<MeiModel>, 16>;

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    let b = |l| Bound::new(l, us(50));
    Timeouts {
        hw_ready: b(ms(5)),
        hbm: b(ms(5)),
        client_init: b(ms(20)),
        cl_connect: b(ms(10)),
        pgi: b(ms(5)),
        d0i3: b(ms(5)),
        send: b(ms(10)),
        recv: b(ms(10)),
    }
}

/// The configuration `Config::for_pci` picks for the model's id, with
/// [`fast`] bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in mei_me_pci_tbl");
    c.timeouts = fast();
    c
}

/// A simulation around a model built from `cfg`, the controller attached
/// (nothing touched) and `init_pci` run.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let config = config_for(&cfg);
    world_with(cfg, &config)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let pci = pci_config(&cfg);
    let sim = Sim::new(MeiModel::new(cfg), DMA_BASE);
    let mut ctrl = Controller::new(sim.mmio(), *config);
    ctrl.init_pci(&pci);
    (sim, ctrl)
}

/// `mei_start()` through enumeration.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> Version {
    sim.run(ctrl.start(sim)).expect("mei start")
}

/// A `deliver` handler that must never be called.
pub fn nothing_else(ib: Inbound<'_>) {
    panic!("unexpected inbound message {ib:?}");
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
