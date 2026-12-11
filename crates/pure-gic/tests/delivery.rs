//! Interrupts end to end: a line rises in the model, the driver
//! acknowledges and ends it.

mod common;

use common::*;
use pure_gic::Trigger;
use pure_gic_model::ModelConfig;

#[test]
fn timer_ppi_level_is_delivered_once_per_assertion() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.rd.set_trigger(27, Trigger::Level).unwrap();
    w.rd.enable(27).unwrap();
    assert_eq!(w.cpu.ack(), None, "nothing yet");
    w.sim.with_device(|m, _| m.set_line(0, 27, true));
    assert!(w.sim.irq_asserted());
    assert_eq!(w.cpu.pending(), Some(27));
    assert_eq!(w.cpu.ack(), Some(27));
    assert!(!w.sim.irq_asserted(), "active, not re-signalled");
    // The handler masks the timer (its line drops), then EOIs.
    w.sim.with_device(|m, _| m.set_line(0, 27, false));
    w.cpu.eoi(27);
    assert_eq!(w.cpu.ack(), None);
    assert!(!w.sim.with_device(|m, _| m.is_active(0, 27)));
    assert_eq!(w.sim.with_device(|m, _| m.acks()), 1);
}

#[test]
fn level_still_high_after_eoi_is_taken_again() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.rd.enable(27).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 27, true));
    assert_eq!(w.cpu.ack(), Some(27));
    w.cpu.eoi(27);
    assert_eq!(w.cpu.ack(), Some(27), "the line never dropped");
    w.cpu.eoi(27);
}

#[test]
fn edge_spi_latches_and_priority_orders_delivery() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    for (i, p) in [(40, 0xc0), (41, 0xa0), (42, 0xa0)] {
        w.dist.set_trigger(i, Trigger::Edge).unwrap();
        w.dist.set_priority(i, p).unwrap();
        w.dist.enable(i).unwrap();
        w.sim.with_device(|m, _| m.pulse(0, i));
    }
    // 41 and 42 share the higher priority: lower INTID first. Nested
    // acknowledge only lets strictly higher priorities through, so finish
    // each one before taking the next.
    let mut order = Vec::new();
    while let Some(i) = w.cpu.ack() {
        order.push(i);
        w.cpu.eoi(i);
    }
    assert_eq!(order, [41, 42, 40]);
}

#[test]
fn higher_priority_preempts_a_running_handler() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.dist.set_priority(40, 0xc0).unwrap();
    w.dist.set_priority(41, 0x80).unwrap();
    w.dist.enable(40).unwrap();
    w.dist.enable(41).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 40, true));
    assert_eq!(w.cpu.ack(), Some(40));
    w.sim.with_device(|m, _| m.set_line(0, 41, true));
    assert_eq!(w.cpu.ack(), Some(41), "preempts");
    assert_eq!(w.cpu.running_priority(), 0x80);
    w.sim.with_device(|m, _| {
        m.set_line(0, 41, false);
        m.set_line(0, 40, false);
    });
    w.cpu.eoi(41);
    w.cpu.eoi(40);
    assert_eq!(w.cpu.running_priority(), 0xff);
}

#[test]
fn split_eoi_drops_at_ack_and_deactivates_at_eoi() {
    let mut w = world_with(ModelConfig::default(), 0, |c| pure_gic::Config {
        split_eoi: true,
        ..c
    });
    bring_up(&mut w);
    w.dist.enable(50).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 50, true));
    assert_eq!(w.cpu.ack(), Some(50));
    assert_eq!(
        w.cpu.running_priority(),
        0xff,
        "priority dropped by EOIR at ack"
    );
    assert!(w.sim.with_device(|m, _| m.is_active(0, 50)), "still active");
    w.sim.with_device(|m, _| m.set_line(0, 50, false));
    w.cpu.eoi(50);
    assert!(!w.sim.with_device(|m, _| m.is_active(0, 50)));
    let last = w.sim.with_device(|m, _| m.sysreg_writes().last().copied());
    assert_eq!(last, Some(("ICC_DIR_EL1", 50)));
    // An unclaimed interrupt is deactivated the same way.
    w.sim.with_device(|m, _| m.pulse(0, 50));
    w.dist.set_pending(50, true).unwrap();
    let i = w.cpu.ack().unwrap();
    w.cpu.deactivate_unhandled(i);
    assert!(!w.sim.with_device(|m, _| m.is_active(0, 50)));
}

#[test]
fn priority_mask_holds_interrupts_back() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.dist.enable(60).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 60, true));
    w.cpu.set_priority_mask(0xc0);
    assert_eq!(w.cpu.ack(), None, "0xc0 is not below PMR 0xc0");
    w.cpu.set_priority_mask(0xf0);
    assert_eq!(w.cpu.ack(), Some(60));
    w.cpu.eoi(60);
}

#[test]
fn spis_follow_their_route() {
    let model = ModelConfig {
        cpus: 2,
        ..ModelConfig::default()
    };
    let mut w0 = world_with(model, 0, |c| c);
    bring_up(&mut w0);
    // PE 1 shares the simulation: its own redistributor and CPU interface.
    let sim = w0.sim.clone();
    let region = pure_hw::Window::new(sim.mmio(), pure_gic_model::REDIST_BASE);
    let off = pure_gic::rdist::find(
        &region,
        2 * pure_gic_model::REDIST_STRIDE,
        None,
        false,
        aff(1),
    )
    .unwrap();
    let rd1 = pure_gic::Redistributor::new(
        pure_hw::Window::new(sim.mmio(), pure_gic_model::REDIST_BASE + off),
        w0.cfg,
    )
    .unwrap();
    let mut cpu1 = pure_gic::CpuInterface::new(pure_gic_model::ModelCpuIf::new(&sim, 1), &w0.cfg);
    cpu1.enable_sre().unwrap();
    let prio = pure_gic::Priorities::new(cpu1.has_group0(), w0.dist.security_disabled());
    sim.run(rd1.wake(&sim)).unwrap();
    sim.run(rd1.init(&sim, &prio)).unwrap();
    cpu1.init(prio.group0);

    w0.dist.enable(70).unwrap();
    assert_eq!(w0.dist.routing(70), Ok(aff(0)));
    // Route to PE 1 while enabled: masked (RWP) around the IROUTER write.
    sim.clear_trace();
    sim.run(w0.dist.route(&sim, 70, aff(1))).unwrap();
    assert_eq!(w0.dist.routing(70), Ok(aff(1)));
    assert_eq!(w0.dist.is_enabled(70), Ok(true), "re-enabled");
    let t = sim.trace();
    let dis = find_write(&t, pure_gic::regs::bank::ICENABLER + 8, |v| v == 1 << 6).unwrap();
    let rt = find_write(&t, pure_gic::regs::gicd::IROUTER + 70 * 8, |v| v == 1).unwrap();
    let en = find_write(&t, pure_gic::regs::bank::ISENABLER + 8, |v| v == 1 << 6).unwrap();
    assert!(dis < rt && rt < en);
    sim.with_device(|m, _| m.set_line(0, 70, true));
    assert_eq!(w0.cpu.ack(), None, "not PE 0's");
    assert_eq!(sim.asserted_vectors(), [1]);
    assert_eq!(cpu1.ack(), Some(70));
    cpu1.eoi(70);
    // SGIs: PE 0 → PE 1 and PE 0 → itself.
    rd1.enable(5).unwrap();
    w0.rd.enable(5).unwrap();
    w0.cpu.send_sgi(&sim, &[aff(1)], 5).unwrap();
    assert_eq!(cpu1.ack(), Some(5));
    cpu1.eoi(5);
    assert_eq!(w0.cpu.ack(), None);
    w0.cpu.send_sgi(&sim, &[aff(0), aff(1)], 5).unwrap();
    assert_eq!(w0.cpu.ack(), Some(5));
    assert_eq!(cpu1.ack(), Some(5));
    let sgi_writes = sim.with_device(|m, _| {
        m.sysreg_writes()
            .iter()
            .filter(|(n, _)| *n == "ICC_SGI1R_EL1")
            .count()
    });
    assert_eq!(sgi_writes, 2, "one write per cluster run");
    assert!(w0.cpu.send_sgi(&sim, &[aff(0)], 16).is_err());
    assert!(
        sim.run(w0.dist.route(&sim, 27, aff(1))).is_err(),
        "PPIs are not routable"
    );
    // Without the erratum nothing extra is needed at EOI.
    assert!(!w0.cpu.needs_dist_deactivate(70, false));
}

#[test]
fn erratum_2941627_flags_remote_spis() {
    let w = world_with(ModelConfig::default(), 0, |c| pure_gic::Config {
        quirks: pure_gic::Quirks::ARM64_2941627,
        ..c
    });
    assert!(w.cpu.needs_dist_deactivate(70, false));
    assert!(!w.cpu.needs_dist_deactivate(70, true));
    assert!(!w.cpu.needs_dist_deactivate(27, false), "PPIs are local");
}
