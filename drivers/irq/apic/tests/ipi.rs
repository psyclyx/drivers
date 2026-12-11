//! IPIs in both modes, the busy bit, the AP start sequence.

mod common;

use core::time::Duration;

use apic::regs::{APIC_ICR, APIC_ICR2, Esr};
use apic::wire::vector::{NMI_VECTOR, RESCHEDULE_VECTOR};
use apic::{Config, Dest, Error, Invalid, Ipi, Quirks, Timeouts, Transport, Unsupported, Wait};
use apic_model::{Fault, ModelConfig};
use common::*;
use hw::{Fence, Instant};
use sim::Access;

fn two() -> ModelConfig {
    ModelConfig {
        cpus: 2,
        ..ModelConfig::default()
    }
}

/// Bring CPU 1's APIC up too (the model's MMIO reaches it once selected).
fn enable_cpu1(w: &World) {
    w.sim.with_device(|m, _| m.set_current_cpu(1));
    w.apic.setup(&w.sim).unwrap();
    w.sim.with_device(|m, _| m.set_current_cpu(0));
}

#[test]
fn self_ipi_is_one_icr_write_after_a_fence() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40))
        .unwrap();
    let t = w.sim.trace();
    let fence = t
        .iter()
        .position(|a| *a == Access::Fence(Fence::DmaWrite))
        .unwrap();
    let icr = find_write(&t, APIC_ICR.offset, |v| v == 0x4_0040).unwrap();
    assert!(fence < icr);
    assert_eq!(
        count_writes(&t, APIC_ICR2.offset),
        0,
        "shorthand skips ICR2"
    );
    assert!(w.apic.irr(0x40));
    assert_eq!(accept(&w.sim, 0), Some(0x40));
    assert!(w.apic.isr(0x40));
    w.apic.eoi();
    assert!(!w.apic.isr(0x40));
}

#[test]
fn physical_shorthand_and_nmi_delivery() {
    let mut w = world(two());
    bring_up(&mut w);
    enable_cpu1(&w);
    w.sim.clear_trace();
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::Physical(1), RESCHEDULE_VECTOR))
        .unwrap();
    let t = w.sim.trace();
    let hi = find_write(&t, APIC_ICR2.offset, |v| v == 1 << 24).unwrap();
    let lo = find_write(&t, APIC_ICR.offset, |v| v == 0xfd).unwrap();
    assert!(hi < lo, "ICR2 before ICR");
    w.sim.with_device(|m, _| {
        assert!(m.irr(1, 0xfd) && !m.irr(0, 0xfd));
    });
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::AllButSelf, 0x61))
        .unwrap();
    w.apic.try_send(&w.sim, Ipi::to(Dest::All, 0x62)).unwrap();
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::Physical(1), NMI_VECTOR))
        .unwrap();
    w.sim.with_device(|m, _| {
        assert!(m.irr(1, 0x61) && !m.irr(0, 0x61));
        assert!(m.irr(1, 0x62) && m.irr(0, 0x62));
        assert_eq!((m.nmis(0), m.nmis(1)), (0, 1));
    });
    assert_eq!(w.sim.asserted_vectors(), [0, 1]);
}

#[test]
fn rejected_and_erroneous_sends() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::SelfOnly, 5)),
        Err(Invalid::Vector { vector: 5 }.into())
    );
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::Physical(256), 0x40)),
        Err(Invalid::Dest { id: 256 }.into())
    );
    // Past the driver's check: the APIC flags it and raises the error vector.
    assert!(w.apic.regs().write_icr(Ipi::to(Dest::SelfOnly, 5)));
    assert!(w.apic.irr(0xfe));
    assert_eq!(accept(&w.sim, 0), Some(0xfe));
    let esr = w.apic.handle_error();
    assert!(esr.is_set(Esr::SENDILL));
    assert!(!w.apic.isr(0xfe), "handle_error EOIs");
    // A destination nobody answers to.
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::Physical(7), 0x40))
        .unwrap();
    assert!(w.apic.read_esr().is_set(Esr::SEND_ACC));
    assert_eq!(
        w.apic.read_esr(),
        Esr(0),
        "latched errors clear on the next write"
    );
}

#[test]
fn busy_icr_is_would_block_and_send_waits_it_out() {
    let model = ModelConfig {
        icr_delay: Duration::from_micros(250),
        ..two()
    };
    let mut w = world(model);
    bring_up(&mut w);
    enable_cpu1(&w);
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::Physical(1), 0x40))
        .unwrap();
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::Physical(1), 0x41)),
        Err(Error::Device(apic::Fault::Busy))
    );
    let t0 = w.sim.now();
    w.sim
        .run(w.apic.send(&w.sim, Ipi::to(Dest::Physical(1), 0x41)))
        .unwrap();
    let waited = w.sim.now().since(t0);
    assert!(
        waited >= Duration::from_micros(200) && waited <= Duration::from_micros(400),
        "{waited:?}"
    );
    w.sim
        .with_device(|m, _| assert!(m.irr(1, 0x40) && m.irr(1, 0x41)));
    // send_mask waits between sends too.
    w.sim
        .run(w.apic.send_mask(&w.sim, &[0, 1], 0x42, true))
        .unwrap();
    w.sim
        .with_device(|m, _| assert!(m.irr(1, 0x42) && !m.irr(0, 0x42)));
}

#[test]
fn stuck_icr_times_out() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(Fault::IcrStuck));
    assert_eq!(
        w.apic.try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40)),
        Err(Error::Device(apic::Fault::Busy))
    );
    let r = w
        .sim
        .run(w.apic.send(&w.sim, Ipi::to(Dest::SelfOnly, 0x41)));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::IcrIdle,
            ..
        })
    ));
    assert!(w.sim.now() >= Instant::from_nanos(100_000_000));
    // The wait reports itself; the driver logs nothing.
    let ev = w.sim.events();
    assert!(
        ev.iter()
            .any(|e| e.starts_with("apic: wait IcrIdle timed out")),
        "{ev:?}"
    );
}

#[test]
fn start_ap_init_init_startup_startup() {
    let mut w = world_with(
        two(),
        Config {
            timeouts: Timeouts::LINUX,
            ..config(&two())
        },
    );
    bring_up(&mut w);
    w.sim.run(w.apic.start_ap(&w.sim, 1, 0x08)).unwrap();
    w.sim.with_device(|m, _| {
        assert_eq!(m.inits(1), 1);
        assert_eq!(m.init_deasserts(1), 1);
        assert_eq!(m.sipis(1), [0x08, 0x08]);
        assert_eq!(m.inits(0), 0);
    });
    let trace = w.sim.trace();
    let assert_at = find_write(&trace, APIC_ICR.offset, |v| v == 0xc500).unwrap();
    let deassert = find_write(&trace, APIC_ICR.offset, |v| v == 0x8500).unwrap();
    let sipi = find_write(&trace, APIC_ICR.offset, |v| v == 0x608).unwrap();
    assert!(assert_at < deassert && deassert < sipi);
    assert_eq!(count_writes(&trace, APIC_ICR.offset), 4);
    // Modern CPU: no INIT delay; two short SIPI pauses each.
    assert!(w.sim.now() < Instant::from_nanos(100_000));

    // QEMU's qemu64 is "AMD family 6": Linux keeps the 10 ms INIT hold.
    let mut w = world(two());
    assert!(w.cfg.quirks.contains(Quirks::INIT_DELAY_10MS));
    assert_eq!(w.cfg.timeouts, Timeouts::LINUX_LEGACY);
    bring_up(&mut w);
    w.sim.run(w.apic.start_ap(&w.sim, 1, 0x9f)).unwrap();
    assert!(w.sim.now() >= Instant::from_nanos(10_000_000));
    w.sim
        .with_device(|m, _| assert_eq!(m.sipis(1), [0x9f, 0x9f]));
}

#[test]
fn start_ap_to_nobody_is_a_delivery_error() {
    let mut w = world(two());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(Fault::DeadCpu(1)));
    let r = w.sim.run(w.apic.start_ap(&w.sim, 1, 0x08));
    match &r {
        Err(Error::Device(apic::Fault::Delivery(esr))) => assert!(esr.is_set(Esr::SEND_ACC)),
        other => panic!("{other:?}"),
    }
    assert!(
        format!("{}", r.unwrap_err()).contains("APIC delivery error"),
        "the error carries what Linux logs"
    );
}

#[test]
fn sync_arb_ids_only_on_legacy_apics() {
    let mut w = world(two());
    bring_up(&mut w);
    w.sim.run(w.apic.sync_arb_ids(&w.sim)).unwrap();
    assert_eq!(count_writes(&w.sim.trace(), APIC_ICR.offset), 0);
    let mut w = world_with(
        two(),
        Config {
            quirks: config(&two()).quirks | Quirks::LEGACY_APIC,
            ..config(&two())
        },
    );
    bring_up(&mut w);
    w.sim.run(w.apic.sync_arb_ids(&w.sim)).unwrap();
    assert_eq!(writes(&w.sim.trace(), APIC_ICR.offset)[0].1, 0x8_8500);
    w.sim.with_device(|m, _| assert_eq!(m.init_deasserts(1), 1));
}

#[test]
fn x2apic_ipis() {
    let model = ModelConfig {
        cpus: 4,
        id_stride: 0x10,
        ..ModelConfig::default()
    };
    let w = world_x2(model, 0);
    w.apic.setup(&w.sim).unwrap();
    // Bring the other three up in x2APIC mode so they accept interrupts.
    for c in 1..4 {
        let msr = apic_model::ModelMsr::new(&w.sim, c);
        apic::mode::enable_x2apic(&msr, &features(&model)).unwrap();
        let other = apic::LocalApic::new(
            apic::X2Apic(msr),
            Config {
                bsp: false,
                ..w.cfg
            },
        )
        .unwrap();
        assert_eq!(other.id(), c as u32 * 0x10);
        other.setup(&w.sim).unwrap();
    }
    // Self: the SELF_IPI register, no fence needed.
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::SelfOnly, 0x40))
        .unwrap();
    assert!(w.apic.irr(0x40));
    assert_eq!(w.sim.with_device(|m, _| m.wrmsr_fences(0)), 0);
    // Physical: weak_wrmsr_fence, one 64-bit write; 32-bit IDs.
    w.apic
        .try_send(&w.sim, Ipi::to(Dest::Physical(0x30), 0x41))
        .unwrap();
    w.sim.with_device(|m, _| {
        assert_eq!(m.wrmsr_fences(0), 1);
        assert!(m.irr(3, 0x41));
    });
    // Cluster mode: every CPU in its own cluster → three logical IPIs.
    w.apic
        .send_cluster(&w.sim, &[0x10, 0x20, 0x30], 0x42)
        .unwrap();
    w.sim.with_device(|m, _| {
        assert_eq!(m.wrmsr_fences(0), 4);
        assert!(m.irr(1, 0x42) && m.irr(2, 0x42) && m.irr(3, 0x42) && !m.irr(0, 0x42));
        assert_eq!(m.gp_faults(0), 0);
    });
    assert_eq!(
        world(ModelConfig::default())
            .apic
            .send_cluster(&w.sim, &[0], 0x40),
        Err(Unsupported::NoX2Apic.into())
    );
}

#[test]
fn x2apic_cluster_collapses_one_cluster() {
    let model = ModelConfig {
        cpus: 4,
        ..ModelConfig::default()
    };
    let w = world_x2(model, 0);
    w.apic.setup(&w.sim).unwrap();
    for c in 1..4 {
        let msr = apic_model::ModelMsr::new(&w.sim, c);
        apic::mode::enable_x2apic(&msr, &features(&model)).unwrap();
        apic::LocalApic::new(apic::X2Apic(msr), w.cfg)
            .unwrap()
            .setup(&w.sim)
            .unwrap();
    }
    w.apic.send_cluster(&w.sim, &[1, 2, 3], 0x50).unwrap();
    w.sim.with_device(|m, _| {
        assert_eq!(m.wrmsr_fences(0), 1, "one write for the whole cluster");
        assert!((1..4).all(|c| m.irr(c, 0x50)) && !m.irr(0, 0x50));
    });
    let _ = w.sim.now();
}
