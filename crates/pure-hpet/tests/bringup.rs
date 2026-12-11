//! Bring-up against the model: attach writes nothing, `enable` follows
//! `hpet_enable()`'s order (sanitise, restart, counting check, legacy
//! routing), the counter runs at the period, `disable` restores the boot
//! configuration.

mod common;

use common::*;
use pure_hpet::regs::{self, Cfg, TnCfg};
use pure_hpet::{Config, Error, Unsupported};
use pure_hpet_model::ModelConfig;
use pure_hw::Mmio;
use pure_sim::{Access, Width};

#[test]
fn attach_reads_only_and_decodes_qemu() {
    let (sim, ctrl) = world(ModelConfig::default());
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "Controller::new wrote: {trace:?}"
    );
    assert!(
        trace.iter().all(|a| matches!(
            a,
            Access::Read {
                width: Width::W32,
                ..
            }
        )),
        "every access is a dword"
    );
    let caps = ctrl.caps();
    assert_eq!(caps.timers, 3);
    assert_eq!(caps.vendor, 0x8086);
    assert_eq!(caps.revision, 1);
    assert!(caps.counter_64bit && caps.legacy_routing);
    assert_eq!(caps.period_fs, PERIOD_FS);
    assert_eq!(ctrl.frequency_hz(), FREQ_HZ);
    assert!(!ctrl.is_enabled());
    assert_eq!(ctrl.boot_cfg(), Cfg(0));
    let t = ctrl.timer_caps(0).unwrap();
    assert!(t.periodic && t.bits64 && !t.fsb);
    assert!(t.can_route(2) && t.can_route(8));
    assert!(matches!(
        ctrl.timer_caps(3),
        Err(Error::Invalid(pure_hpet::Invalid::Timer(3)))
    ));
    assert_eq!(ctrl.ns_to_ticks(1_000_000), 100_000);
    assert_eq!(ctrl.ticks_to_ns(100_000), 1_000_000);
}

#[test]
fn attach_rejects_bad_period_gone_and_policy() {
    let sim = pure_sim::Sim::new(
        pure_hpet_model::HpetModel::new(ModelConfig {
            period_fs: 0,
            ..ModelConfig::default()
        }),
        pure_sim::BusAddr(0),
    );
    assert!(matches!(
        pure_hpet::Controller::new(sim.mmio(), Config::default_x86()),
        Err(Error::Unsupported(Unsupported::Period(0)))
    ));
    let sim = pure_sim::Sim::new(
        pure_hpet_model::HpetModel::new(ModelConfig {
            period_fs: 100_000_001,
            ..ModelConfig::default()
        }),
        pure_sim::BusAddr(0),
    );
    assert!(matches!(
        pure_hpet::Controller::new(sim.mmio(), Config::default_x86()),
        Err(Error::Unsupported(Unsupported::Period(100_000_001)))
    ));
    let sim = pure_sim::Sim::new(
        pure_hpet_model::HpetModel::new(ModelConfig::default()),
        pure_sim::BusAddr(0),
    );
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        pure_hpet::Controller::new(sim.mmio(), Config::default_x86()),
        Err(Error::ControllerGone)
    ));
    // hpet=disable
    let sim = pure_sim::Sim::new(
        pure_hpet_model::HpetModel::new(ModelConfig::default()),
        pure_sim::BusAddr(0),
    );
    let mut cfg = Config::default_x86();
    cfg.policy.disable = true;
    assert!(pure_hpet::Controller::new(sim.mmio(), cfg).is_err());
    // CONFIG_HPET_EMULATE_RTC with one timer.
    let sim = pure_sim::Sim::new(
        pure_hpet_model::HpetModel::new(ModelConfig {
            timers: 1,
            ..ModelConfig::default()
        }),
        pure_sim::BusAddr(0),
    );
    assert!(matches!(
        pure_hpet::Controller::new(sim.mmio(), Config::default_x86()),
        Err(Error::Unsupported(Unsupported::NoLegacyRouting))
    ));
    let mut cfg = Config::default_x86();
    cfg.emulate_rtc = false;
    assert!(pure_hpet::Controller::new(sim.mmio(), cfg).is_ok());
}

#[test]
fn enable_follows_hpet_enable_order() {
    let (sim, mut ctrl) = world(ModelConfig {
        boot_cfg: 3,
        boot_route: 2,
        boot_unknown_bits: 0x80,
        ..ModelConfig::default()
    });
    sim.clear_trace();
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.is_enabled());
    let trace = sim.trace();
    // Global config sanitised first: ENABLE and LEGACY cleared (unknown bit 7 kept).
    let gcfg = writes(&trace, regs::HPET_CFG.offset);
    assert_eq!(gcfg[0], (Width::W32, 0x80), "sanitised write {gcfg:?}");
    // Per-timer: ENABLE/LEVEL/FSB cleared, route and caps kept.
    for n in 0..3 {
        let w = writes(&trace, regs::hpet_tn_cfg(n).offset);
        assert_eq!(w.len(), 1, "timer {n}: {w:?}");
        let v = TnCfg(w[0].1 as u32);
        assert!(!v.is_set(TnCfg::ENABLE) && !v.is_set(TnCfg::LEVEL) && !v.is_set(TnCfg::FSB));
        assert_eq!(v.get(TnCfg::ROUTE), 2);
        assert!(v.is_set(TnCfg::PERIODIC_CAP));
    }
    // Then restart: stop (ENABLE clear), reset counter lo+hi, start.
    let stop = gcfg.len() - 3;
    assert_eq!(gcfg[stop].1 & 1, 0);
    let reset_lo = find_write(&trace, regs::HPET_COUNTER.offset, |v| v == 0).unwrap();
    let reset_hi = find_write(&trace, regs::HPET_COUNTER_HI.offset, |v| v == 0).unwrap();
    let start = gcfg[stop + 1];
    assert_eq!(start.1 & 1, 1);
    assert!(reset_lo < reset_hi);
    let last_tcfg = trace
        .iter()
        .rposition(|a| matches!(a, Access::Write { offset, .. } if *offset >= 0x100))
        .unwrap();
    assert!(last_tcfg < reset_lo, "timers sanitised before the restart");
    // Finally legacy routing on.
    assert_eq!(gcfg.last().unwrap().1 & 3, 3);
    assert!(ctrl.legacy_routing());
    assert!(sim.with_device(|m, _| m.running()));
    let logs = sim.logs();
    assert!(
        logs.iter()
            .any(|(_, l)| l.contains("Global config: Unknown bits 0x80"))
    );
    assert!(
        logs.iter()
            .any(|(_, l)| l.contains("Channel #0 config: Unknown bits 0x80"))
    );
    assert!(logs.iter().any(|(_, l)| l.starts_with("hpet: ")));
}

#[test]
fn counter_runs_at_the_period() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let c0 = ctrl.read_counter();
    let c64_0 = ctrl.read_counter64();
    sim.advance(ms(10));
    let c1 = ctrl.read_counter();
    let c64_1 = ctrl.read_counter64();
    assert_eq!(c1.wrapping_sub(c0), 1_000_000, "10 ms at 100 MHz");
    assert_eq!(c64_1 - c64_0, 1_000_000);
    assert_eq!(ctrl.ticks_to_ns(u64::from(c1 - c0)), 10_000_000);
    // Stopping freezes it; restarting zeroes it.
    ctrl.stop_counter();
    let frozen = ctrl.read_counter();
    sim.advance(ms(1));
    assert_eq!(ctrl.read_counter(), frozen);
    ctrl.restart_counter();
    assert!(ctrl.read_counter() < 10);
    sim.advance(us(100));
    assert_eq!(ctrl.read_counter(), 10_000);
}

#[test]
fn counter64_hi_lo_hi_is_consistent_across_wrap() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // Put the counter just below a 32-bit wrap.
    ctrl.stop_counter();
    sim.mmio().write(regs::HPET_COUNTER, 0xffff_ff00);
    sim.mmio().write(regs::HPET_COUNTER_HI, 0);
    ctrl.start_counter();
    sim.advance(us(100)); // 10000 ticks -> wraps the low dword
    let c = ctrl.read_counter64();
    assert_eq!(c, 0xffff_ff00 + 10_000);
    assert_eq!(c >> 32, 1);
}

#[test]
fn disable_restores_boot_configuration() {
    // Firmware left it running with legacy routing and timer 0 routed to 2.
    let (sim, mut ctrl) = world(ModelConfig {
        boot_cfg: 3,
        boot_route: 2,
        ..ModelConfig::default()
    });
    assert_eq!(ctrl.boot_cfg(), Cfg(3));
    bring_up(&sim, &mut ctrl);
    let mut t0 = timer(&sim, &ctrl, 0);
    t0.set_state_oneshot();
    sim.clear_trace();
    ctrl.disable();
    assert!(!ctrl.is_enabled());
    let trace = sim.trace();
    let gcfg = writes(&trace, regs::HPET_CFG.offset);
    // Boot config with ENABLE cleared, timers restored, then boot config as it was.
    assert_eq!(gcfg[0].1, 2);
    assert_eq!(gcfg[1].1, 3);
    let t0w = find_write(&trace, regs::hpet_tn_cfg(0).offset, |_| true).unwrap();
    let g1 = find_write(&trace, regs::HPET_CFG.offset, |v| v == 3).unwrap();
    assert!(t0w < g1, "timers restored before the block is re-enabled");
    assert_eq!(sim.with_device(|m, _| m.timer_cfg(0)) & 0x4, 0);
    assert_eq!(sim.with_device(|m, _| m.timer_cfg(0) >> 9) & 0x1f, 2);
    assert!(sim.with_device(|m, _| m.running()));

    // A block that was stopped at boot stays stopped.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    ctrl.disable();
    assert!(!sim.with_device(|m, _| m.running()));
}

#[test]
fn legacy_routing_policy() {
    let mut cfg = Config::default_x86();
    cfg.legacy_routing = false;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.legacy_routing());
    ctrl.set_legacy_routing(true).unwrap();
    assert!(ctrl.legacy_routing());
    ctrl.set_legacy_routing(false).unwrap();
    assert!(!ctrl.legacy_routing());

    let (sim, mut ctrl) = world(ModelConfig {
        legacy_cap: false,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.legacy_routing());
    assert!(matches!(
        ctrl.set_legacy_routing(true),
        Err(Error::Unsupported(Unsupported::NoLegacyRouting))
    ));
}

#[test]
fn status_is_rw1c() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t = timer(&sim, &ctrl, 2);
    t.set_trigger(pure_hpet::Trigger::Level);
    t.set_state_oneshot();
    t.set_next_event(1000).unwrap();
    sim.advance(us(20));
    assert_eq!(ctrl.status(), 1 << 2);
    assert!(t.is_pending());
    ctrl.ack_status(1 << 1);
    assert_eq!(ctrl.status(), 1 << 2, "acking another bit leaves it");
    t.ack();
    assert_eq!(ctrl.status(), 0);
    assert_eq!(sim.with_device(|m, _| m.stats().status_acks), 2);
}
