//! Recovery paths: spurious and error interrupts, an APIC that leaves the
//! bus, firmware-enabled x2APIC.

mod common;

use apic::regs::{APIC_ICR, Esr};
use apic::{
    Config, Dest, Error, Ipi, LocalApic, Polarity, Route, Spurious, Trigger, X2Apic, X2ApicState,
    mode,
};
use apic_model::{ApicModel, ModelConfig, ModelMsr};
use common::*;
use sim::DMA_BASE;
use sim::Sim;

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
    assert!(
        format!("{}", Error::Device(apic::Fault::Delivery(esr)))
            .contains("Received illegal vector")
    );
}

#[test]
fn vanished_after_attach() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40)),
        Err(Error::Gone)
    );
    // The bounded wait reports the APIC gone at once, not after 100 ms.
    let r = w
        .sim
        .run(w.apic.send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40)));
    assert_eq!(r, Err(Error::Gone));
    assert_eq!(w.sim.now(), hw::Instant::ZERO);
    assert_eq!(count_writes(&w.sim.trace(), APIC_ICR.offset), 0);
}

#[test]
fn firmware_enabled_x2apic() {
    let model = ModelConfig {
        start_x2apic: true,
        ..ModelConfig::default()
    };
    let sim = Sim::new(ApicModel::new(model), DMA_BASE);
    let msr = ModelMsr::new(&sim, 0);
    let f = features(&model);
    assert_eq!(mode::check_x2apic(&msr, &f, false), X2ApicState::On);
    let regs = X2Apic(msr.clone());
    let cfg = Config::for_regs(&regs, &cpu(), f, true);
    let apic = LocalApic::new(regs, cfg).unwrap();
    assert!(apic.setup(&sim).unwrap());
    apic.try_send(&sim, Ipi::to(Dest::SelfOnly, 0x77)).unwrap();
    assert_eq!(accept(&sim, 0), Some(0x77));
    // EOI over the MSR, value zero (non-zero would #GP).
    apic.eoi();
    assert!(!apic.isr(0x77));
    assert_eq!(sim.with_device(|m, _| m.gp_faults(0)), 0);
}

// Fault-sweep findings (probe `GoneAfter`): each of these used to decode
// an all-ones register as data.

#[test]
fn page_leaving_after_lvr_is_gone_not_apic_id_0xff() {
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), DMA_BASE);
    let m = probe::fault::Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 1 });
    assert_eq!(
        LocalApic::new(apic::XApic(&m), config(&ModelConfig::default())).err(),
        Some(Error::Gone)
    );
}

#[test]
fn setup_on_a_departed_page_is_gone_without_an_eoi_storm() {
    // An all-ones ISR asked for 256 EOIs and setup reported "stale ISR".
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.vanish());
    w.sim.clear_trace();
    assert_eq!(w.apic.setup(&w.sim), Err(Error::Gone));
    assert!(w.sim.trace().len() < 8, "{}", w.sim.trace().len());
    // Mid-sequence: gone at the ISR read.
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), DMA_BASE);
    let m = probe::fault::Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 6 });
    let apic = LocalApic::new(apic::XApic(&m), config(&ModelConfig::default())).unwrap();
    assert_eq!(apic.setup(&sim), Err(Error::Gone));
    assert!(m.accesses() < 16, "{}", m.accesses());
}

#[test]
fn departed_ioapic_entries_are_gone_not_a_stuck_remote_irr() {
    // An all-ones low word decoded as a masked level ExtINT entry with
    // remote IRR set; clear_IO_APIC reported Fault::RemoteIrrStuck.
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.io.read_entry(0), Err(Error::Gone));
    assert_eq!(w.io.clear_all(&w.sim), Err(Error::Gone));
    assert_eq!(w.io.mask(3), Err(Error::Gone));
    assert_eq!(w.io.unmask(3), Err(Error::Gone));
    assert_eq!(w.io.is_active(3), Err(Error::Gone));
}

#[test]
fn ioapic_leaving_between_id_and_version_is_gone() {
    // Linux skips only all three registers reading all ones; a window that
    // left after register 0 attached with 255 entries.
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), DMA_BASE);
    let m = probe::fault::Faulty::new(
        hw::Window::new(sim.mmio(), apic_model::IOAPIC_BASE),
        probe::fault::GoneAfter { accesses: 2 },
    );
    assert_eq!(apic::IoApic::new(&m, 0, false).err(), Some(Error::Gone));
}

#[test]
fn calibrating_a_departed_timer_is_gone_not_too_slow() {
    // TMCCT all ones twice gave a delta of 0 (TimerTooSlow); once, a
    // nonsense frequency.
    let model = ModelConfig {
        tsc_deadline: false,
        ..ModelConfig::default()
    };
    let mut w = world(model);
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.vanish());
    let mut t = apic::Timer::new(w.apic.regs(), apic::NoMsr, &w.cfg, true);
    let r = w.sim.run(t.calibrate(&w.sim, hw::time::ms(10)));
    assert_eq!(r, Err(Error::Gone));
    assert_eq!(t.input_hz(), None);
}

#[test]
fn start_ap_on_a_departed_page_is_gone_not_a_delivery_error() {
    // An all-ones ESR read as "APIC delivery error".
    let model = ModelConfig {
        cpus: 2,
        ..ModelConfig::default()
    };
    let start = |plan: Option<u64>| {
        let sim = Sim::new(ApicModel::new(model), DMA_BASE);
        let m = probe::fault::Faulty::new(
            sim.mmio(),
            probe::fault::GoneAfter {
                accesses: plan.unwrap_or(u64::MAX),
            },
        );
        let apic = LocalApic::new(apic::XApic(&m), config(&model)).unwrap();
        let before = m.accesses();
        let r = sim.run(apic.start_ap(&sim, 1, 0x08));
        (r, before, m.accesses())
    };
    let (r, before, after) = start(None);
    assert_eq!(r, Ok(()));
    // The last access is the final ESR read after the second STARTUP.
    let (r, ..) = start(Some(after - 1));
    assert_eq!(r, Err(Error::Gone));
    assert!(after - 1 > before);
}
