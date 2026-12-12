//! Shared scaffolding for the scenario tests: a simulated USB4 host
//! (NHI, host router and whatever the model plugs in), the configuration
//! Linux would pick for it, the bring-up, and the one set of shortened
//! bounds the fault tests use.
#![allow(dead_code, unreachable_pub)]

use hw::PciKey;
use hw::time::{ms, us};
use hw::wait::Bound;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use thunderbolt::cm::{Changes, Domain};
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::{Config, Controller, Timeouts};
use thunderbolt_model::{ModelConfig, ThunderboltModel, pci_config};

pub type S = Sim<ThunderboltModel>;
pub type Nhi = Controller<SimMmio<ThunderboltModel>>;
pub type Chan = Ctl<SimMmio<ThunderboltModel>, SimDma<ThunderboltModel>>;
/// Eight routers of up to twelve adapters, eight tunnels.
pub type Dom = Domain<8, 12, 8>;

/// Linux's bounds, shortened so fault tests run quickly in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        host_reset: Bound::new(ms(50), us(20)),
        mailbox: Bound::new(ms(5), us(20)),
        fw_ready: Bound::new(ms(30), ms(3)),
        ctl: Bound::new(ms(5), us(50)),
        router_bit: Bound::new(ms(5), us(100)),
        router_op: Bound::new(ms(5), us(100)),
        port_up: Bound::new(ms(20), ms(1)),
        hop_drain: Bound::new(ms(5), us(20)),
        usb3_ack: Bound::new(ms(5), us(50)),
        ltssm: Bound::new(ms(5), us(50)),
        link_width: Bound::new(ms(5), us(100)),
        dp_handshake: Bound::new(ms(5), us(50)),
        dp_cm_ack: Bound::new(ms(5), us(50)),
        pcie_bridge: Bound::new(ms(5), us(50)),
        dprx: ms(200),
        ..Timeouts::LINUX
    }
}

/// The configuration `Config::for_pci` picks for the model's function.
pub fn config_for(cfg: &ModelConfig) -> Config {
    Config::for_pci(PciKey::read_from(&pci_config(cfg))).expect("an NHI id")
}

/// [`config_for`] with [`fast`] bounds.
pub fn fast_config(cfg: &ModelConfig) -> Config {
    Config {
        timeouts: fast(),
        ..config_for(cfg)
    }
}

/// Everything a test drives.
pub struct World {
    pub sim: S,
    pub nhi: Nhi,
    pub ctl: Chan,
    pub dom: Dom,
    pub config: Config,
}

/// The model built from `cfg` with the driver attached (nothing touched).
pub fn world(cfg: ModelConfig) -> World {
    let config = config_for(&cfg);
    world_with(cfg, &config)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> World {
    let sim = Sim::new(ThunderboltModel::new(cfg), DMA_BASE);
    let nhi = Controller::new(sim.mmio(), *config).expect("attach");
    let ctl = Ctl::new(
        sim.mmio(),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(FRAMES_BYTES, 4096),
        config,
    )
    .expect("control channel");
    let dom = Domain::new(config);
    World {
        sim,
        nhi,
        ctl,
        dom,
        config: *config,
    }
}

/// `nhi_probe()` + `tb_start()`: power, reset, the control channel, the
/// host router; then whatever the plug events find.
pub fn bring_up(w: &mut World, pci: &sim::pci::ConfigBytes) -> Changes {
    let World {
        sim,
        nhi,
        ctl,
        dom,
        config,
    } = w;
    sim.run(nhi.init_pci(&*sim, pci)).expect("init_pci");
    sim.run(nhi.reset(&*sim)).expect("reset");
    ctl.start(&*sim, nhi).expect("ctl start");
    let mut c = sim
        .run(dom.start(&*sim, ctl, config.host_reset))
        .expect("cm start");
    c.added += settle(w).added;
    assert_clean(w);
    c
}

/// The model saw nothing a correct connection manager does not do.
pub fn assert_clean(w: &World) {
    let v = w.sim.with_device(|m, _| m.violations().to_vec());
    assert!(v.is_empty(), "model violations: {v:#?}");
}

/// Let links train and handle every event (`process`).
pub fn settle(w: &mut World) -> Changes {
    w.sim.advance(ms(10));
    w.sim
        .run(w.dom.process(&w.sim, &mut w.ctl))
        .expect("process")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write};
