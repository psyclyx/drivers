//! The driver, the model and the simulator compiled to WebAssembly: bring
//! up a GICv3 the way Linux does, deliver a timer PPI, an SPI routed to a
//! second PE and an SGI; then the same on a GICv2.
//!
//! ```text
//! cargo build -p pure-gic-model --example gic_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/gic_wasm_demo.wasm
//! ```

use pure_gic::wire::affinity::cpu_to_affinity;
use pure_gic::{
    Config, CpuInterface, Distributor, Firmware, Priorities, Redistributor, Trigger, rdist, v2,
};
use pure_gic_model::{
    CPU_IF_BASE, CPU_IF_LEN, GicModel, ModelConfig, ModelCpuIf, REDIST_BASE, REDIST_STRIDE,
};
use pure_hw::{BusAddr, Window};
use pure_sim::Sim;

fn main() {
    let model = ModelConfig {
        cpus: 2,
        ..ModelConfig::default()
    };
    let sim = Sim::new(GicModel::new(model), BusAddr(0x4000_0000));
    sim.set_tracing(false);
    let cfg = Config::for_regs(&sim.mmio(), &Firmware::default(), false);
    let dist = Distributor::new(sim.mmio(), cfg).expect("GICv3");
    println!(
        "GICv{} IIDR {:#010x}: {} SPIs, {} INTIDs, quirks {:?}",
        dist.arch(),
        dist.iidr().0,
        dist.line_nr() - 32,
        dist.id_nr(),
        cfg.quirks
    );
    let region = Window::new(sim.mmio(), REDIST_BASE);
    let mut pes = Vec::new();
    for pe in 0..2 {
        let aff = cpu_to_affinity(pe, false);
        let off = rdist::find(&region, 2 * REDIST_STRIDE, None, false, aff).expect("redistributor");
        let rd =
            Redistributor::new(Window::new(sim.mmio(), REDIST_BASE + off), cfg).expect("attach");
        let cpu = CpuInterface::new(ModelCpuIf::new(&sim, pe as usize), &cfg);
        cpu.enable_sre().expect("SRE");
        pes.push((rd, cpu, aff));
    }
    let prio = Priorities::new(pes[0].1.has_group0(), dist.security_disabled());
    println!("  gic_prio_init: {prio:?}");
    sim.run(dist.init(&sim, &prio, pes[0].2))
        .expect("gic_dist_init");
    for (rd, cpu, aff) in &mut pes {
        sim.run(rd.wake(&sim)).expect("wake");
        sim.run(rd.init(&sim, &prio)).expect("gic_cpu_init");
        cpu.init(prio.group0);
        println!(
            "  PE aff {aff:#x}: redistributor {} ({} PPIs), {} priority bits",
            rd.processor_number(),
            rd.nr_ppis(),
            cpu.pribits()
        );
    }

    // The virtual timer's PPI on PE 0, level-triggered.
    let (rd0, cpu0, _) = &pes[0];
    rd0.set_trigger(27, Trigger::Level).expect("PPI 27");
    rd0.enable(27).expect("enable");
    sim.with_device(|m, _| m.set_line(0, 27, true));
    let i = cpu0.ack().expect("timer interrupt");
    sim.with_device(|m, _| m.set_line(0, 27, false));
    cpu0.eoi(i);
    println!("  PE 0 took INTID {i} (timer PPI)");

    // SPI 40 routed to PE 1.
    dist.enable(40).expect("enable");
    sim.run(dist.route(&sim, 40, pes[1].2)).expect("route");
    sim.with_device(|m, _| m.set_line(0, 40, true));
    assert_eq!(cpu0.ack(), None);
    let i = pes[1].1.ack().expect("PE 1 gets it");
    sim.with_device(|m, _| m.set_line(0, 40, false));
    pes[1].1.eoi(i);
    println!("  PE 1 took INTID {i} (SPI routed to aff {:#x})", pes[1].2);

    // An SGI from PE 0 to PE 1.
    pes[1].0.enable(1).expect("enable SGI");
    cpu0.send_sgi(&sim, &[pes[1].2], 1).expect("SGI");
    let i = pes[1].1.ack().expect("SGI arrives");
    pes[1].1.eoi(i);
    println!("  PE 1 took INTID {i} (SGI from PE 0)");

    // GICv2.
    let sim = Sim::new(GicModel::new(ModelConfig::gicv2()), BusAddr(0x4000_0000));
    let cfg = Config::for_gicv2(&Firmware::default(), false, CPU_IF_LEN);
    let dist = v2::Distributor::new(sim.mmio(), cfg).expect("GICv2");
    dist.init();
    let cpu = v2::CpuInterface::new(Window::new(sim.mmio(), CPU_IF_BASE), &cfg);
    let mask = cpu.init(&dist);
    dist.enable(27).expect("enable");
    sim.with_device(|m, _| m.set_line(0, 27, true));
    let a = cpu.ack().expect("timer");
    sim.with_device(|m, _| m.set_line(0, 27, false));
    cpu.eoi(a);
    println!(
        "GICv2: {} lines, CPU mask {mask:#x}, took INTID {} (Arm GICv2 CPU interface: {})",
        dist.gic_irqs(),
        a.intid,
        cpu.is_arm_gicv2()
    );
}
