//! Shared scaffolding for the scenario tests: a simulated TPM behind the
//! TIS or the CRB register set, helpers to bring it up, and the trace
//! scans.
// `world_with` takes its configs by value (D7.6), whatever their size.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use hw::Bound;
use sim::{DMA_BASE, Sim, SimMmio};
use tpm::crb::{Crb, CrbLayout, CrbRegion, StartMethod};
use tpm::ctrl::{Config, Controller, Interface, Startup, Timeouts};
use tpm::tis::Tis;
use tpm_model::{ModelConfig, TpmModel};

pub type S = Sim<TpmModel>;
pub type M = SimMmio<TpmModel>;
pub type TisCtrl = Controller<Tis<M>>;
pub type CrbCtrl = Controller<Crb<M>>;

/// `TPM_BUFSIZE`.
pub const BUF: usize = 4096;

#[allow(unused_imports)]
pub use hw::time::{ms, us};

/// A command buffer.
pub fn buf() -> Vec<u8> {
    vec![0u8; BUF]
}

/// Linux's configuration with the long bounds shortened so fault tests
/// run fast in virtual time (the simulator jumps time; this is about
/// iteration counts).
pub fn fast() -> Config {
    let timeouts = Timeouts {
        timeout_a: ms(20),
        timeout_b: ms(40),
        timeout_c: ms(10),
        timeout_d: ms(10),
        tpm2_timeout_a: ms(20),
        tpm2_timeout_b: ms(40),
        tpm2_timeout_c: ms(10),
        tpm2_timeout_d: ms(10),
        retry_delay: ms(2),
        retry_delay_max: ms(50),
        response_cap: ms(100),
        crb: Bound {
            limit: ms(20),
            ..Timeouts::LINUX.crb
        },
        ..Timeouts::LINUX
    };
    Config {
        timeouts,
        ..Config::LINUX
    }
}

/// A simulation around a TIS model built from `cfg` and a controller with
/// Linux's defaults.
pub fn world(cfg: ModelConfig) -> (S, TisCtrl) {
    world_with(cfg, Config::LINUX)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, TisCtrl) {
    let sim = Sim::new(TpmModel::new(cfg), DMA_BASE);
    let ctrl = Controller::new(Tis::new(sim.mmio()), config).expect("attach");
    (sim, ctrl)
}

/// A simulation around a CRB model and a controller whose layout was
/// discovered with `CrbLayout::identify` (as `crb_map_io` would).
pub fn world_crb(cfg: ModelConfig) -> (S, CrbCtrl) {
    world_crb_with(cfg, Config::LINUX)
}

pub fn world_crb_with(cfg: ModelConfig, config: Config) -> (S, CrbCtrl) {
    let sim = Sim::new(TpmModel::new(cfg), DMA_BASE);
    let (pa, len) = sim.with_device(|m, _| (m.crb().config().region_pa, m.region_len()));
    let regs = sim.mmio();
    let layout = sim
        .run(CrbLayout::identify(
            &sim,
            &config,
            &regs,
            CrbRegion::canonical(pa, len),
            StartMethod::CommandBuffer,
        ))
        .expect("crb layout");
    let ctrl = Controller::new(
        Crb::new(sim.mmio(), layout, StartMethod::CommandBuffer, false),
        config,
    )
    .expect("attach");
    (sim, ctrl)
}

/// `tpm_tis_core_init`/`crb_acpi_probe` + `tpm_chip_bootstrap`: init, start,
/// probe, auto startup, PCR allocation. Leaves the locality held.
pub fn bring_up<X: Interface>(sim: &S, ctrl: &mut Controller<X>, buf: &mut [u8]) -> Startup {
    sim.run(ctrl.init(sim)).expect("init");
    sim.run(ctrl.start(sim)).expect("start");
    sim.run(ctrl.identify(sim, buf)).expect("probe");
    let st = sim.run(ctrl.auto_startup(sim, buf)).expect("auto_startup");
    sim.run(ctrl.get_pcr_allocation(sim, buf))
        .expect("pcr allocation");
    st
}

/// The SHA-256 chain a PCR holds after `digests` were extended into it.
pub fn chain256(digests: &[[u8; 32]]) -> [u8; 32] {
    let mut pcr = [0u8; 32];
    for d in digests {
        let mut input = pcr.to_vec();
        input.extend_from_slice(d);
        pcr = tpm_model::sha::sha256(&input);
    }
    pcr
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
