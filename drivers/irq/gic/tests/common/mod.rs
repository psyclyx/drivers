//! Shared scaffolding: a simulated GIC and the driver's three parts
//! attached to it.
#![allow(dead_code, unreachable_pub)]

use gic::Timeouts;
use gic::wire::affinity::cpu_to_affinity;
use gic::{Config, CpuInterface, Distributor, Firmware, Priorities, Redistributor, rdist, v2};
use gic_model::{
    CPU_IF_BASE, CPU_IF_LEN, GicModel, ModelConfig, ModelCpuIf, REDIST_BASE, REDIST_STRIDE,
};
use hw::time::us;
use hw::{Bound, Window};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<GicModel>;
pub type Regs = SimMmio<GicModel>;
pub type Dist = Distributor<Regs>;
pub type Rdist = Redistributor<Window<Regs>>;
pub type Cpu = CpuInterface<ModelCpuIf>;

/// The GICv3 parts of PE `cpu`.
pub struct World {
    pub sim: S,
    pub cfg: Config,
    pub dist: Dist,
    pub rd: Rdist,
    pub cpu: Cpu,
}

/// A simulation around a model built from `model`, PE 0 attached with
/// Linux's defaults at EL1 without EL2.
pub fn world(model: ModelConfig) -> World {
    world_with(model, config(model))
}

/// Linux's configuration for `model` at EL1 without EL2
/// (`Config::for_regs` reads the model's `GICD_IIDR`).
pub fn config(model: ModelConfig) -> Config {
    Config::for_iidr(model.iidr, &Firmware::default(), false)
}

/// The bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        rwp: Bound::new(us(50), us(1)),
        waker: Bound::new(us(50), us(1)),
    }
}

/// [`world`] under `cfg`.
pub fn world_with(model: ModelConfig, cfg: Config) -> World {
    world_on(model, 0, cfg)
}

/// [`world_with`] for PE `pe`.
pub fn world_on(model: ModelConfig, pe: usize, cfg: Config) -> World {
    let sim = Sim::new(GicModel::new(model), DMA_BASE);
    let dist = Distributor::new(sim.mmio(), cfg).expect("distributor attaches");
    let region = Window::new(sim.mmio(), REDIST_BASE);
    let len = model.cpus * REDIST_STRIDE;
    let off = rdist::find(&region, len, None, false, aff(pe)).expect("redistributor found");
    let rd = Redistributor::new(Window::new(sim.mmio(), REDIST_BASE + off), cfg)
        .expect("redistributor attaches");
    let cpu = CpuInterface::new(ModelCpuIf::new(&sim, pe), &cfg);
    World {
        sim,
        cfg,
        dist,
        rd,
        cpu,
    }
}

/// PE `n`'s routing affinity (the model gives PE `n` Aff0 = `n`).
pub fn aff(n: usize) -> u64 {
    cpu_to_affinity(n as u64, false)
}

/// `gic_init_bases` → `gic_cpu_init` on the boot PE: SRE, priorities,
/// distributor, redistributor, CPU interface. Returns the priorities.
pub fn bring_up(w: &mut World) -> Priorities {
    w.cpu.enable_sre().expect("SRE");
    let prio = Priorities::new(w.cpu.has_group0(), w.dist.security_disabled());
    w.sim
        .run(w.dist.init(&w.sim, &prio, aff(0)))
        .expect("dist init");
    w.sim.run(w.rd.wake(&w.sim)).expect("wake");
    w.sim.run(w.rd.init(&w.sim, &prio)).expect("rdist init");
    w.cpu.init(prio.group0);
    prio
}

/// The GICv2 parts.
pub struct World2 {
    pub sim: S,
    pub dist: v2::Distributor<Regs>,
    pub cpu: v2::CpuInterface<Window<Regs>>,
}

pub fn world_v2(model: ModelConfig, hyp: bool) -> World2 {
    let sim = Sim::new(GicModel::new(model), DMA_BASE);
    let cfg = Config::for_gicv2(&Firmware::default(), hyp, CPU_IF_LEN);
    let dist = v2::Distributor::new(sim.mmio(), cfg).expect("attaches");
    let cpu = v2::CpuInterface::new(Window::new(sim.mmio(), CPU_IF_BASE), &cfg);
    World2 { sim, dist, cpu }
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
