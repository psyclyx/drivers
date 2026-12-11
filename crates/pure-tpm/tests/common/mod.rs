//! Shared scaffolding for the scenario tests: a simulated TPM behind the
//! TIS or the CRB register set, helpers to bring it up, and the trace
//! scans.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_sim::{BusAddr, Sim, SimMmio};
use pure_tpm::crb::{Crb, CrbLayout, CrbRegion, StartMethod};
use pure_tpm::ctrl::{Config, Controller, Interface, Startup, Timeouts};
use pure_tpm::tis::Tis;
use pure_tpm_model::{ModelConfig, TpmModel};

pub type S = Sim<TpmModel>;
pub type M = SimMmio<TpmModel>;
pub type TisCtrl = Controller<Tis<M>>;
pub type CrbCtrl = Controller<Crb<M>>;

/// `TPM_BUFSIZE`.
pub const BUF: usize = 4096;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// A command buffer.
pub fn buf() -> Vec<u8> {
    vec![0u8; BUF]
}

/// Linux's bounds with the long ones shortened so fault tests run fast in
/// virtual time (the simulator jumps time; this is about iteration counts).
pub fn fast() -> Timeouts {
    Timeouts {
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
        crb: ms(20),
        ..Timeouts::LINUX
    }
}

/// Linux's configuration with [`fast`] bounds.
pub fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::LINUX
    }
}

/// A simulation around a TIS model built from `cfg` and a controller with
/// Linux's defaults.
pub fn world(cfg: ModelConfig) -> (S, TisCtrl) {
    world_with(cfg, &Config::LINUX)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, TisCtrl) {
    let sim = Sim::new(TpmModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(Tis::new(sim.mmio()), *config).expect("attach");
    (sim, ctrl)
}

/// A simulation around a CRB model and a controller whose layout was
/// discovered with `CrbLayout::probe` (as `crb_map_io` would).
pub fn world_crb(cfg: ModelConfig) -> (S, CrbCtrl) {
    world_crb_with(cfg, &Config::LINUX)
}

pub fn world_crb_with(cfg: ModelConfig, config: &Config) -> (S, CrbCtrl) {
    let sim = Sim::new(TpmModel::new(cfg), BusAddr(0x1000_0000));
    let (pa, len) = sim.with_device(|m, _| (m.crb().config().region_pa, m.region_len()));
    let regs = sim.mmio();
    let layout = sim
        .run(CrbLayout::probe(
            &sim,
            &config.timeouts,
            &regs,
            CrbRegion::canonical(pa, len),
            StartMethod::CommandBuffer,
        ))
        .expect("crb layout");
    let ctrl = Controller::new(
        Crb::new(sim.mmio(), layout, StartMethod::CommandBuffer, false),
        *config,
    )
    .expect("attach");
    (sim, ctrl)
}

/// `tpm_tis_core_init`/`crb_acpi_probe` + `tpm_chip_bootstrap`: init, start,
/// probe, auto startup, PCR allocation. Leaves the locality held.
pub fn bring_up<X: Interface>(sim: &S, ctrl: &mut Controller<X>, buf: &mut [u8]) -> Startup {
    sim.run(ctrl.init(sim)).expect("init");
    sim.run(ctrl.start(sim)).expect("start");
    sim.run(ctrl.probe(sim, buf)).expect("probe");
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
        pcr = pure_tpm_model::sha::sha256(&input);
    }
    pcr
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
