//! Shared scaffolding: a simulated set of APICs and the driver attached
//! to them.
#![allow(dead_code, unreachable_pub)]

use apic::Timeouts;
use apic::wire::cpuid::{CpuId, Features, Vendor};
use apic::{Config, IoApic, LocalApic, X2Apic, XApic};
use apic_model::{ApicModel, IOAPIC_BASE, ModelConfig, ModelMsr};
use hw::Window;
use hw::time::{ms, us};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<ApicModel>;
pub type Regs = SimMmio<ApicModel>;
pub type XLapic = LocalApic<XApic<Regs>>;
pub type X2Lapic = LocalApic<X2Apic<ModelMsr>>;
pub type Io = IoApic<Window<Regs>>;

/// QEMU's `qemu64` CPU under TCG (AMD vendor, family 6 model 6) with
/// what the model offers.
pub fn cpu() -> CpuId {
    CpuId {
        vendor: Vendor::Amd,
        family: 6,
        model: 6,
        stepping: 3,
        microcode: 0,
    }
}

pub fn features(m: &ModelConfig) -> Features {
    Features {
        apic: true,
        x2apic: m.x2apic,
        tsc_deadline: m.tsc_deadline,
        hypervisor: true,
        arat: true,
    }
}

/// The xAPIC world: CPU 0's local APIC through MMIO, the I/O APIC.
pub struct World {
    pub sim: S,
    pub cfg: Config,
    pub apic: XLapic,
    pub io: Io,
}

/// Linux's bounds with the IPI wait shortened (the model sends in
/// microseconds).
pub fn fast() -> Timeouts {
    Timeouts {
        icr_idle: hw::Bound::new(ms(5), us(100)),
        ..Timeouts::LINUX
    }
}

/// What Linux decides for the boot CPU of the machine `model` builds
/// (`Config::for_cpu` with the model's `APIC_LVR` version).
pub fn config(model: &ModelConfig) -> Config {
    Config::for_cpu(&cpu(), features(model), true, model.version)
}

pub fn world(model: ModelConfig) -> World {
    world_with(model, config(&model))
}

pub fn world_with(model: ModelConfig, cfg: Config) -> World {
    let sim = Sim::new(ApicModel::new(model), DMA_BASE);
    let regs = XApic(sim.mmio());
    let apic = LocalApic::new(regs, cfg).expect("local APIC attaches");
    let io = IoApic::new(Window::new(sim.mmio(), IOAPIC_BASE), 0, false).expect("I/O APIC");
    World { sim, cfg, apic, io }
}

/// `setup_local_APIC` on the BSP and `clear_IO_APIC`.
pub fn bring_up(w: &mut World) {
    assert!(w.apic.setup(&w.sim).unwrap(), "no stale ISR");
    w.io.clear_all(&w.sim).expect("clear_IO_APIC");
    w.sim.clear_trace();
}

/// The x2APIC world on CPU `cpu`: switched to x2APIC mode through its
/// `MSR_IA32_APICBASE` first.
pub struct World2 {
    pub sim: S,
    pub cfg: Config,
    pub msr: ModelMsr,
    pub apic: X2Lapic,
}

pub fn world_x2(model: ModelConfig, cpu_index: usize) -> World2 {
    let sim = Sim::new(ApicModel::new(model), DMA_BASE);
    let msr = ModelMsr::new(&sim, cpu_index);
    let f = features(&model);
    apic::mode::enable_x2apic(&msr, &f).expect("x2APIC on");
    let regs = X2Apic(msr.clone());
    let cfg = Config::for_regs(&regs, &cpu(), f, cpu_index == 0);
    let apic = LocalApic::new(regs, cfg).expect("x2APIC attaches");
    World2 {
        sim,
        cfg,
        msr,
        apic,
    }
}

/// Take the highest deliverable interrupt on CPU `cpu` as the CPU would
/// with interrupts enabled.
pub fn accept(sim: &S, cpu: usize) -> Option<u8> {
    sim.with_device(|m, _| m.accept(cpu))
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
