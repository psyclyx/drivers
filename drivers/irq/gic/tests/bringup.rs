//! The Linux bring-up sequence against the model: register order,
//! system-register order, the state it leaves behind.

mod common;

use common::*;
use gic::regs::{GicdCtlr, bank, gicd};
use gic::{Priorities, Trigger, rdist};
use gic_model::{ModelConfig, REDIST_BASE, REDIST_STRIDE};
use hw::Window;

#[test]
fn gic_dist_init_order_follows_linux() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let t = w.sim.trace();
    // Disable first, enable with ARE_NS | G1A | G1 after the SPI set-up,
    // route last.
    let off = find_write(&t, gicd::CTLR.offset, |v| v == 0).expect("disable");
    let grp = find_write(&t, bank::IGROUPR + 4, |v| v == 0xffff_ffff).expect("SPIs group 1");
    let cfg = find_write(&t, bank::ICFGR + 8, |v| v == 0).expect("SPIs level");
    let pri = find_write(&t, bank::IPRIORITYR + 32, |v| v == 0xc0c0_c0c0).expect("SPI priority");
    let act = find_write(&t, bank::ICACTIVER + 4, |v| v == 0xffff_ffff).expect("deactivate");
    let dis = find_write(&t, bank::ICENABLER + 4, |v| v == 0xffff_ffff).expect("disable SPIs");
    let on = find_write(&t, gicd::CTLR.offset, |v| v == 0x13).expect("enable");
    let route = find_write(&t, gicd::IROUTER.offset + 32 * 8, |v| v == 0).expect("route SPI 32");
    assert!(
        off < grp && grp < cfg && cfg < pri && pri < act && act < dis && dis < on && on < route
    );
    assert_eq!(
        count_writes(&t, gicd::IROUTER.offset + 287 * 8),
        1,
        "every SPI routed"
    );
    assert_eq!(
        count_writes(&t, gicd::IROUTER.offset + 288 * 8),
        0,
        "and no more"
    );
    let g = w.sim.with_device(|m, _| m.gicd_ctlr());
    assert_eq!(GicdCtlr(g), GicdCtlr(0x13));
    assert_eq!(w.dist.line_nr(), 288);
    assert_eq!(w.dist.arch(), 3);
}

#[test]
fn gic_cpu_init_order_follows_linux() {
    let mut w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.clear_sysreg_writes());
    let prio = bring_up(&mut w);
    assert_eq!(prio, Priorities::new(true, true));
    let rd_t = w.sim.trace();
    // Redistributor: wake (WAKER), group 1, deactivate + disable, priorities.
    let waker = find_write(&rd_t, REDIST_BASE + 0x14, |v| v & 2 == 0).expect("wake");
    let grp =
        find_write(&rd_t, REDIST_BASE + 0x1_0080, |v| v == 0xffff_ffff).expect("SGI/PPI group 1");
    let pri =
        find_write(&rd_t, REDIST_BASE + 0x1_041c, |v| v == 0xc0c0_c0c0).expect("PPI priorities");
    assert!(waker < grp && grp < pri);
    let sys: Vec<&str> = w
        .sim
        .with_device(|m, _| m.sysreg_writes().iter().map(|(n, _)| *n).collect());
    // gic_enable_sre, gic_has_group0 (write, restore), then gic_cpu_sys_reg_init.
    assert_eq!(
        sys,
        [
            "ICC_SRE_EL1",
            "ICC_PMR_EL1",
            "ICC_PMR_EL1",
            "ICC_PMR_EL1",
            "ICC_BPR1_EL1",
            "ICC_CTLR_EL1",
            "ICC_AP0R0_EL1",
            "ICC_AP1R0_EL1",
            "ICC_IGRPEN1_EL1"
        ]
    );
    let writes = w.sim.with_device(|m, _| m.sysreg_writes().to_vec());
    assert_eq!(
        writes[1],
        ("ICC_PMR_EL1", 0x08),
        "BIT(8 - pribits) with 5 bits"
    );
    assert_eq!(writes[3], ("ICC_PMR_EL1", 0xf0), "DEFAULT_PMR_VALUE");
    assert_eq!(writes[5], ("ICC_CTLR_EL1", 0), "EOImode 0 without EL2");
    assert_eq!(w.cpu.pribits(), 5);
    assert!(!w.cpu.split_eoi());
    assert!(!w.cpu.has_rss());
    assert_eq!(w.rd.nr_ppis(), 16);
    assert_eq!(w.rd.processor_number(), 0);
    assert_eq!(w.rd.affinity(), 0);
    assert!(w.sim.with_device(|m, _| m.is_group1(0, 27)));
    assert_eq!(w.sim.with_device(|m, _| m.priority(0, 27)), 0xc0);
}

#[test]
fn split_eoi_with_el2_and_eight_priority_bits() {
    let model = ModelConfig {
        pribits: 8,
        ..ModelConfig::default()
    };
    let mut w = world_with(
        model,
        gic::Config {
            split_eoi: true,
            ..config(model)
        },
    );
    w.sim.with_device(|m, _| m.clear_sysreg_writes());
    bring_up(&mut w);
    let sys: Vec<&str> = w
        .sim
        .with_device(|m, _| m.sysreg_writes().iter().map(|(n, _)| *n).collect());
    // Four AP0R and four AP1R, highest first (Linux's fallthrough).
    assert_eq!(
        &sys[6..],
        [
            "ICC_AP0R3_EL1",
            "ICC_AP0R2_EL1",
            "ICC_AP0R1_EL1",
            "ICC_AP0R0_EL1",
            "ICC_AP1R3_EL1",
            "ICC_AP1R2_EL1",
            "ICC_AP1R1_EL1",
            "ICC_AP1R0_EL1",
            "ICC_IGRPEN1_EL1"
        ]
    );
    assert_eq!(
        w.sim.with_device(|m, _| m.sysreg_writes()[5]),
        ("ICC_CTLR_EL1", 2)
    );
}

#[test]
fn security_enabled_shifts_distributor_priorities() {
    // Two security states, Group 0 ours: gic_prio_init programs the
    // non-secure view (0xc0 → 0x80), which the CPU sees as 0xc0 again.
    let mut w = world(ModelConfig {
        security_disabled: false,
        ..ModelConfig::default()
    });
    let prio = bring_up(&mut w);
    assert_eq!(
        (prio.irq, prio.group0, prio.security_disabled),
        (0x80, true, false)
    );
    assert_eq!(w.sim.with_device(|m, _| m.priority(0, 40)), 0x80);
    w.dist.enable(40).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 40, true));
    assert_eq!(w.cpu.pending(), Some(40));
    assert_eq!(w.cpu.ack(), Some(40));
    assert_eq!(w.cpu.running_priority(), 0xc0);
    w.cpu.eoi(40);
    // With SCR_EL3.FIQ set, Group 0 is not ours and nothing is shifted.
    let mut w = world(ModelConfig {
        security_disabled: false,
        group0_owned: false,
        ..ModelConfig::default()
    });
    let prio = bring_up(&mut w);
    assert_eq!((prio.irq, prio.group0), (0xc0, false));
}

#[test]
fn rk3399_insecure_integration_sets_ds() {
    let mut w = world_with(
        ModelConfig {
            security_disabled: false,
            ds_writable: true,
            iidr: 0x0000_043b,
            ..ModelConfig::default()
        },
        gic::Config::for_iidr(
            0x0000_043b,
            &gic::Firmware {
                machine: &["rockchip,rk3399"],
                ..gic::Firmware::default()
            },
            false,
        ),
    );
    assert!(w.cfg.quirks.contains(gic::Quirks::INSECURE));
    w.cpu.enable_sre().unwrap();
    let g0 = w.cpu.has_group0();
    assert!(!w.dist.security_disabled());
    assert!(
        w.sim
            .run(w.dist.force_security_disabled(&w.sim, g0))
            .unwrap()
    );
    assert!(w.dist.security_disabled());
    assert!(
        w.sim
            .logs()
            .iter()
            .any(|(_, l)| l.contains("security disabled"))
    );
    // Without Group 0 the quirk can only warn.
    let model = ModelConfig {
        security_disabled: false,
        ds_writable: true,
        ..ModelConfig::default()
    };
    let w2 = world_with(
        model,
        gic::Config {
            quirks: gic::Quirks::INSECURE,
            ..config(model)
        },
    );
    assert!(
        !w2.sim
            .run(w2.dist.force_security_disabled(&w2.sim, false))
            .unwrap()
    );
    assert!(
        w2.sim
            .logs()
            .iter()
            .any(|(_, l)| l.contains("pNMI forbidden"))
    );
    let _ = &mut w;
}

#[test]
fn redistributors_are_found_by_affinity() {
    let model = ModelConfig {
        cpus: 4,
        ..ModelConfig::default()
    };
    let w = world_on(model, 3, config(model));
    assert_eq!(w.rd.processor_number(), 3);
    assert!(w.rd.typer().is_set(gic::regs::GicrTyper::LAST));
    let region = Window::new(w.sim.mmio(), REDIST_BASE);
    assert_eq!(
        rdist::find(&region, 4 * REDIST_STRIDE, None, false, aff(2)),
        Ok(2 * REDIST_STRIDE)
    );
    assert_eq!(
        rdist::find(
            &region,
            4 * REDIST_STRIDE,
            Some(REDIST_STRIDE),
            false,
            aff(1)
        ),
        Ok(REDIST_STRIDE)
    );
    // Not there: the walk stops at Last.
    assert_eq!(
        rdist::find(&region, 16 * REDIST_STRIDE, None, false, aff(5)),
        Err(gic::Unsupported::NoRedistributor { affinity: 5 }.into())
    );
    // An ACPI single-redistributor region only has the first.
    assert!(rdist::find(&region, 4 * REDIST_STRIDE, None, true, aff(1)).is_err());
    // A region that is not a redistributor.
    let junk = Window::new(w.sim.mmio(), 0x1_0000);
    assert!(rdist::find(&junk, REDIST_STRIDE, None, false, aff(0)).is_err());
}

#[test]
fn triggers_priorities_and_state() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    // PPI 27 level (the timer), SPI 33 edge, SGI only edge.
    assert_eq!(w.rd.set_trigger(27, Trigger::Level), Ok(true));
    assert_eq!(w.rd.trigger(27), Ok(Trigger::Level));
    assert_eq!(w.rd.set_trigger(3, Trigger::Edge), Ok(true));
    assert!(w.rd.set_trigger(3, Trigger::Level).is_err());
    w.dist.set_trigger(33, Trigger::Edge).unwrap();
    assert_eq!(w.dist.trigger(33), Ok(Trigger::Edge));
    w.dist.set_priority(33, 0xa0).unwrap();
    assert_eq!(w.dist.priority(33), Ok(0xa0));
    w.rd.set_priority(27, 0x90).unwrap();
    assert_eq!(w.rd.priority(27), Ok(0x90));
    // Wrong frame.
    assert!(w.dist.enable(27).is_err());
    assert!(w.rd.enable(33).is_err());
    assert!(w.dist.enable(288).is_err(), "past ITLinesNumber");
    assert!(w.dist.enable(8192).is_err(), "LPIs are not ours");
    assert!(w.rd.enable(1056).is_err(), "no EPPIs");
    // State bits.
    w.dist.set_pending(33, true).unwrap();
    assert_eq!(w.dist.is_pending(33), Ok(true));
    w.dist.set_pending(33, false).unwrap();
    assert_eq!(w.dist.is_pending(33), Ok(false));
    w.dist.set_active(33, true).unwrap();
    assert_eq!(w.dist.is_active(33), Ok(true));
    w.dist.set_active(33, false).unwrap();
    assert_eq!(w.dist.is_active(33), Ok(false));
    w.rd.set_pending(27, true).unwrap();
    assert_eq!(w.rd.is_pending(27), Ok(true));
    w.rd.set_pending(27, false).unwrap();
    w.rd.set_active(27, true).unwrap();
    assert_eq!(w.rd.is_active(27), Ok(true));
    w.rd.set_active(27, false).unwrap();
    assert_eq!(w.rd.is_active(27), Ok(false));
    w.rd.enable(27).unwrap();
    assert_eq!(w.rd.is_enabled(27), Ok(true));
    w.sim.run(w.rd.mask(&w.sim, 27)).unwrap();
    assert_eq!(w.rd.is_enabled(27), Ok(false));
    w.dist.enable(33).unwrap();
    assert_eq!(w.dist.is_enabled(33), Ok(true));
    w.sim.run(w.dist.mask(&w.sim, 33)).unwrap();
    assert_eq!(w.dist.is_enabled(33), Ok(false));
}

#[test]
fn stop_puts_the_redistributor_to_sleep() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.cpu.stop();
    assert_eq!(w.sim.run(w.rd.sleep(&w.sim)), Ok(true));
    assert_eq!(
        w.sim.with_device(|m, _| m.sysreg_writes().last().copied()),
        Some(("ICC_IGRPEN1_EL1", 0))
    );
    w.sim.run(w.rd.wake(&w.sim)).unwrap();
}

#[test]
fn pending_snapshot_preserves_masked_interrupts() {
    let w = world(ModelConfig {
        it_lines: 31,
        ..ModelConfig::default()
    });
    for id in (32..64).chain([64, 991, 992, 1019]) {
        w.dist.set_pending(id, true).unwrap();
    }
    let mut words = [0x55; 32];
    assert_eq!(w.dist.pending_spis(&mut []), Ok(0));
    assert_eq!(w.dist.pending_spis(&mut words[..30]), Ok(30));
    assert_eq!(words[0], u32::MAX);
    assert_eq!(words[1], 1);
    assert!(words[2..29].iter().all(|v| *v == 0));
    assert_eq!(words[29], 1 << 31);
    assert_eq!(words[30], 0x55);
    assert_eq!(w.dist.pending_spis(&mut words), Ok(31));
    assert_eq!(words[30], 1 | (1 << 27));
    assert_eq!(words[31], 0x55);
    for id in (32..64).chain([64, 991, 992, 1019]) {
        assert_eq!(w.dist.is_pending(id), Ok(true));
    }
}
