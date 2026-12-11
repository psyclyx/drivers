//! The driver, the model and the simulator compiled to WebAssembly: set
//! up a local APIC the way Linux does, route a level-triggered I/O APIC
//! pin and take it, arm the timer, send IPIs, then do the same over
//! x2APIC MSRs.
//!
//! ```text
//! cargo build -p pure-apic-model --example apic_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/apic_wasm_demo.wasm
//! ```

use core::time::Duration;

use pure_apic::wire::cpuid::{CpuId, Features, Vendor};
use pure_apic::{
    Config, Dest, IoApic, Ipi, LocalApic, NoMsr, Polarity, Timer, Trigger, X2Apic, XApic, mode,
};
use pure_apic_model::{ApicModel, IOAPIC_BASE, ModelConfig, ModelMsr};
use pure_hw::{BusAddr, Window};
use pure_sim::Sim;

fn main() {
    let model = ModelConfig {
        cpus: 2,
        ..ModelConfig::default()
    };
    let sim = Sim::new(ApicModel::new(model), BusAddr(0x10_0000));
    sim.set_tracing(false);
    let cpu = CpuId::from_signature(Vendor::Intel, 0x0005_06e3, 0xf0);
    let features = Features {
        apic: true,
        x2apic: true,
        tsc_deadline: true,
        hypervisor: false,
        arat: true,
    };
    let regs = XApic(sim.mmio());
    let cfg = Config::for_regs(&regs, &cpu, features, true);
    let apic = LocalApic::new(regs, cfg).expect("local APIC");
    println!(
        "local APIC {} version {:#x}, {} LVTs, quirks {:?}, TSC deadline {}",
        apic.id(),
        apic.version(),
        apic.maxlvt() + 1,
        cfg.quirks,
        cfg.tsc_deadline
    );
    apic.setup(&sim);
    println!(
        "  setup_local_APIC: SPIV {:#x}, TPR {:#x}",
        apic.spiv().0,
        apic.task_priority()
    );

    let mut io = IoApic::new(Window::new(sim.mmio(), IOAPIC_BASE), 0, false).expect("I/O APIC");
    io.clear_all(&sim).expect("clear_IO_APIC");
    println!(
        "I/O APIC {} version {:#x}, {} pins",
        io.id(),
        io.version(),
        io.entries()
    );
    let pin = io
        .route_gsi(16, 0x41, apic.id(), Trigger::Level, Polarity::Low)
        .unwrap();
    io.unmask(pin).unwrap();
    sim.with_device(|m, _| m.set_line(pin, false)); // active low: asserted
    println!(
        "  GSI 16 asserted: IRR {} TMR {} remote IRR {}",
        apic.irr(0x41),
        apic.tmr(0x41),
        io.is_active(pin).unwrap()
    );
    let v = sim.with_device(|m, _| m.accept(0)).unwrap();
    sim.with_device(|m, _| m.set_line(pin, true));
    let ioapic_eoi = apic.eoi_level(v);
    println!(
        "  took {v:#x}; EOI broadcast, I/O APIC EOI needed: {ioapic_eoi}; remote IRR {}",
        io.is_active(pin).unwrap()
    );

    let mut timer = Timer::new(
        apic.regs(),
        NoMsr,
        &Config {
            tsc_deadline: false,
            ..cfg
        },
        true,
    );
    let hz = sim
        .run(timer.calibrate(&sim, Duration::from_millis(100)))
        .unwrap();
    timer.set_state_oneshot(&sim);
    timer.set_next_event(timer.ns_to_delta(1_000_000).unwrap());
    sim.advance(Duration::from_millis(1));
    println!(
        "  timer: {hz} Hz input, one-shot 1 ms pending {}",
        timer.is_pending()
    );
    sim.with_device(|m, _| m.accept(0));
    apic.eoi();

    sim.with_device(|m, _| m.set_current_cpu(1));
    apic.setup(&sim);
    sim.with_device(|m, _| m.set_current_cpu(0));
    apic.try_send(&sim, Ipi::to(Dest::Physical(1), 0xfd))
        .unwrap();
    let delivered = sim.with_device(|m, _| m.irr(1, 0xfd));
    sim.run(apic.start_ap(&sim, 1, 0x08)).unwrap();
    sim.with_device(|m, _| {
        println!(
            "  IPI to CPU 1: IRR {delivered}; INIT/SIPI: {} INIT, SIPIs {:?}",
            m.inits(1),
            m.sipis(1)
        );
    });

    // x2APIC on a fresh machine.
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), BusAddr(0));
    let msr = ModelMsr::new(&sim, 0);
    mode::enable_x2apic(&msr, &features).unwrap();
    let apic = LocalApic::new(X2Apic(msr.clone()), cfg).unwrap();
    apic.setup(&sim);
    let mut timer = Timer::new(apic.regs(), &msr, &cfg, true);
    timer.set_state_oneshot(&sim);
    timer.set_next_deadline(250_000);
    sim.advance(Duration::from_millis(1));
    apic.try_send(&sim, Ipi::to(Dest::SelfOnly, 0x50)).unwrap();
    println!(
        "x2APIC {}: logical {:#x}, deadline timer pending {}, self-IPI pending {}, #GP {}",
        apic.id(),
        apic.logical_id(),
        timer.is_pending(),
        apic.irr(0x50),
        sim.with_device(|m, _| m.gp_faults(0))
    );
}
