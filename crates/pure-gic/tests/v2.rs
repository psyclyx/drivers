//! GICv2 against the model.

mod common;

use common::*;
use pure_gic::Trigger;
use pure_gic::regs::{bank, gicv2};
use pure_gic_model::ModelConfig;

#[test]
fn bring_up_and_deliver() {
    let w = world_v2(ModelConfig::gicv2(), false);
    assert_eq!(w.dist.gic_irqs(), 288);
    assert_eq!(w.dist.cpu_mask(), 1);
    w.dist.init();
    let mask = w.cpu.init(&w.dist);
    assert_eq!(mask, 1);
    assert!(w.cpu.is_arm_gicv2());
    let t = w.sim.trace();
    let off = find_write(&t, gicv2::CTRL.offset, |v| v == 0).unwrap();
    let tgt = find_write(&t, bank::ITARGETSR + 32, |v| v == 0x0101_0101).unwrap();
    let pri = find_write(&t, bank::IPRIORITYR + 32, |v| v == 0xa0a0_a0a0).unwrap();
    let on = find_write(&t, gicv2::CTRL.offset, |v| v == 1).unwrap();
    assert!(off < tgt && tgt < pri && pri < on);
    assert_eq!(count_writes(&t, bank::ITARGETSR + 284), 1);

    // The timer PPI, level.
    assert_eq!(w.dist.set_trigger(27, Trigger::Level), Ok(true));
    w.dist.enable(27).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 27, true));
    assert_eq!(w.cpu.pending(), Some(27));
    let a = w.cpu.ack().unwrap();
    assert_eq!(a.intid, 27);
    w.sim.with_device(|m, _| m.set_line(0, 27, false));
    w.cpu.eoi(a);
    assert_eq!(w.cpu.ack(), None);

    // A self-SGI carries its source in IAR and is EOId with it.
    w.dist.enable(2).unwrap();
    w.dist.send_sgi_self(2).unwrap();
    let a = w.cpu.ack().unwrap();
    assert_eq!((a.intid, a.source_cpu()), (2, 0));
    w.cpu.eoi(a);
    w.dist.send_sgi(&w.sim, 1, 2).unwrap();
    assert_eq!(w.cpu.ack().map(|a| a.intid), Some(2));
    assert!(w.dist.send_sgi(&w.sim, 1, 16).is_err());
    assert!(w.dist.send_sgi_self(16).is_err());
}

#[test]
fn targets_and_split_eoi() {
    let model = ModelConfig {
        cpus: 2,
        ..ModelConfig::gicv2()
    };
    let w = world_v2(model, true);
    w.dist.init();
    w.cpu.init(&w.dist);
    assert_eq!(w.dist.cpus(), 2);
    // Send SPI 40 to CPU 1 only; CPU 0 sees nothing.
    w.dist.set_targets(40, 2).unwrap();
    assert_eq!(w.dist.targets(40), Ok(2));
    assert!(w.dist.set_targets(27, 2).is_err());
    w.dist.enable(40).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 40, true));
    assert_eq!(w.cpu.ack(), None);
    w.sim.with_device(|m, _| m.set_current_cpu(1));
    w.cpu.init(&w.dist);
    let a = w.cpu.ack().unwrap();
    assert_eq!(a.intid, 40);
    // EOImodeNS: priority dropped already, DIR deactivates.
    assert!(w.sim.with_device(|m, _| m.is_active(0, 40)));
    w.sim.with_device(|m, _| m.set_line(0, 40, false));
    w.cpu.eoi(a);
    assert!(!w.sim.with_device(|m, _| m.is_active(0, 40)));
    w.cpu.stop();
    assert_eq!(w.cpu.pending(), None);
}

#[test]
fn rmw_quirk_and_state() {
    let sim = pure_sim::Sim::new(
        pure_gic_model::GicModel::new(ModelConfig::gicv2()),
        pure_hw::BusAddr(0),
    );
    let fw = pure_gic::Firmware {
        compatible: &["arm,pl390"],
        machine: &["renesas,emev2"],
        ..pure_gic::Firmware::default()
    };
    let cfg = pure_gic::Config::for_gicv2(&fw, false, 0x1000);
    let d = pure_gic::v2::Distributor::new(sim.mmio(), cfg).unwrap();
    d.set_targets(41, 1).unwrap();
    let t = sim.trace();
    assert_eq!(
        writes(&t, bank::ITARGETSR + 40),
        [(pure_sim::Width::W32, 0x0000_0100)]
    );
    assert_eq!(d.targets(41), Ok(1));
    // State, trigger and priority.
    assert!(d.set_trigger(3, Trigger::Level).is_err());
    assert_eq!(d.set_trigger(3, Trigger::Edge), Ok(true));
    assert_eq!(d.set_trigger(41, Trigger::Edge), Ok(true));
    assert_eq!(d.trigger(41), Ok(Trigger::Edge));
    d.set_priority(41, 0x80).unwrap();
    assert_eq!(d.priority(41), Ok(0x80));
    d.set_pending(41, true).unwrap();
    assert_eq!(d.is_pending(41), Ok(true));
    d.set_pending(41, false).unwrap();
    d.set_active(41, true).unwrap();
    assert_eq!(d.is_active(41), Ok(true));
    d.set_active(41, false).unwrap();
    d.enable(41).unwrap();
    assert_eq!(d.is_enabled(41), Ok(true));
    d.disable(41).unwrap();
    assert_eq!(d.is_enabled(41), Ok(false));
    assert!(d.enable(288).is_err());
    assert_eq!(d.iidr().0, 0x0200_043b);
}
