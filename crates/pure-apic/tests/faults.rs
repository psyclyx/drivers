//! Recovery paths: spurious and error interrupts, an APIC that leaves the
//! bus, firmware-enabled x2APIC.

mod common;

use common::*;
use pure_apic::regs::{APIC_ICR, Esr};
use pure_apic::{
    Config, Dest, Error, Ipi, LocalApic, Polarity, Route, Spurious, Trigger, X2Apic, X2ApicState,
    mode,
};
use pure_apic_model::{ApicModel, ModelConfig, ModelMsr};
use pure_hw::BusAddr;
use pure_sim::Sim;

#[test]
fn spurious_outcomes() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    assert_eq!(w.apic.handle_spurious(0xff), Spurious::SpuriousVector);
    assert_eq!(w.apic.handle_spurious(0x40), Spurious::NotPending);
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40))
        .unwrap();
    assert_eq!(accept(&w.sim, 0), Some(0x40));
    let eois = w.sim.with_device(|m, _| m.eois(0));
    assert_eq!(w.apic.handle_spurious(0x40), Spurious::Acked);
    assert_eq!(w.sim.with_device(|m, _| m.eois(0)), eois + 1);
    assert!(!w.apic.isr(0x40));
}

#[test]
fn illegal_vector_from_the_ioapic_raises_the_error_vector() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let r = Route {
        masked: false,
        ..Route::fixed(5, 0, Trigger::Edge, Polarity::High)
    };
    w.io.set_route(4, r).unwrap();
    w.sim.with_device(|m, _| m.set_line(4, true));
    assert!(w.apic.irr(0xfe));
    assert_eq!(accept(&w.sim, 0), Some(0xfe));
    let esr = w.apic.handle_error();
    assert!(esr.is_set(Esr::RECVILL));
    assert!(format!("{}", Error::Delivery(esr)).contains("Received illegal vector"));
}

#[test]
fn vanished_after_attach() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40)),
        Err(Error::ControllerGone)
    );
    // The bounded wait reports the APIC gone at once, not after 100 ms.
    let r = w
        .sim
        .run(w.apic.send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40)));
    assert_eq!(r, Err(Error::ControllerGone));
    assert_eq!(w.sim.now(), pure_hw::Instant::ZERO);
    assert_eq!(count_writes(&w.sim.trace(), APIC_ICR.offset), 0);
}

#[test]
fn firmware_enabled_x2apic() {
    let model = ModelConfig {
        start_x2apic: true,
        ..ModelConfig::default()
    };
    let sim = Sim::new(ApicModel::new(model), BusAddr(0));
    let msr = ModelMsr::new(&sim, 0);
    let f = features(&model);
    assert_eq!(mode::check_x2apic(&msr, &f, false), X2ApicState::On);
    let regs = X2Apic(msr.clone());
    let cfg = Config::for_regs(&regs, &cpu(), f, true);
    let apic = LocalApic::new(regs, cfg).unwrap();
    assert!(apic.setup(&sim));
    apic.try_send(&sim, Ipi::to(Dest::SelfOnly, 0x77)).unwrap();
    assert_eq!(accept(&sim, 0), Some(0x77));
    // EOI over the MSR, value zero (non-zero would #GP).
    apic.eoi();
    assert!(!apic.isr(0x77));
    assert_eq!(sim.with_device(|m, _| m.gp_faults(0)), 0);
}
