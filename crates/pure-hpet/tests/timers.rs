//! Comparators against the model: routing, one-shot arming with the
//! `-ETIME` rule, the periodic write-twice protocol and its cadence,
//! shutdown, mask/unmask, FSB routes.

mod common;

use common::*;
use pure_hpet::regs::{self, TnCfg};
use pure_hpet::wire::HPET_MIN_PROG_DELTA;
use pure_hpet::{Error, FsbRoute, Invalid, Route, Trigger, Unsupported};
use pure_hpet_model::ModelConfig;
use pure_hw::Mmio;
use pure_sim::{Access, Width};

#[test]
fn oneshot_fires_once_and_level_status_shows_it() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t0 = timer(&sim, &ctrl, 0);
    assert_eq!(t0.index(), 0);
    t0.set_trigger(Trigger::Level);
    t0.set_state_oneshot();
    let cfg = t0.cfg();
    assert!(cfg.is_set(TnCfg::ENABLE) && cfg.is_set(TnCfg::BIT32) && cfg.is_set(TnCfg::LEVEL));
    assert!(!cfg.is_set(TnCfg::PERIODIC));
    let before = t0.read_counter();
    t0.set_next_event(100_000).unwrap(); // 1 ms
    assert_eq!(t0.comparator().wrapping_sub(before), 100_000);
    sim.advance(us(900));
    assert!(!t0.is_pending());
    assert_eq!(sim.with_device(|m, _| m.fired(0)), 0);
    sim.advance(us(200));
    assert!(t0.is_pending());
    assert_eq!(sim.with_device(|m, _| m.fired(0)), 1);
    // Legacy routing: timer 0 is IOAPIC input 2.
    assert_eq!(sim.asserted_vectors(), vec![2]);
    t0.ack();
    assert!(!sim.irq_asserted());
    sim.advance(ms(50));
    assert_eq!(sim.with_device(|m, _| m.fired(0)), 1, "one-shot fires once");
}

#[test]
fn set_next_event_reports_etime_when_too_close() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t1 = timer(&sim, &ctrl, 1);
    t1.set_state_oneshot();
    // A delta below HPET_MIN_CYCLES is too close even with the counter frozen
    // between the two reads (virtual time does not move inside the call).
    assert_eq!(t1.set_next_event(127), Err(Error::Elapsed));
    assert_eq!(t1.set_next_event(128), Ok(()));
    assert_eq!(t1.set_next_event(HPET_MIN_PROG_DELTA), Ok(()));
    // Zero / wrapped deltas are "already ahead".
    assert_eq!(t1.set_next_event(0), Err(Error::Elapsed));
    assert_eq!(t1.set_next_event(u32::MAX), Err(Error::Elapsed));
    // The comparator write landed each time (Linux writes before deciding).
    assert_eq!(sim.with_device(|m, _| m.stats().comparator_writes), 5);
}

#[test]
fn periodic_writes_twice_with_setval_and_fires_at_the_period() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t1 = timer(&sim, &ctrl, 1);
    t1.set_trigger(Trigger::Level);
    sim.clear_trace();
    let t_start = sim.now();
    let delta = sim
        .run(t1.set_state_periodic(&sim, 1_000_000))
        .expect("periodic");
    assert_eq!(delta, 100_000);
    let trace = sim.trace();
    // Order: CFG stop, counter read, Tn_CFG with ENABLE|PERIODIC|SETVAL|32BIT,
    // CMP = now + delta, (1 us), CMP = delta, CFG start.
    let stop = find_write(&trace, regs::HPET_CFG.offset, |v| v & 1 == 0).unwrap();
    let tcfg = find_write(&trace, regs::hpet_tn_cfg(1).offset, |v| {
        let c = TnCfg(v as u32);
        c.is_set(TnCfg::ENABLE)
            && c.is_set(TnCfg::PERIODIC)
            && c.is_set(TnCfg::SETVAL)
            && c.is_set(TnCfg::BIT32)
    })
    .unwrap();
    let cmps = writes(&trace, regs::hpet_tn_cmp(1).offset);
    assert_eq!(cmps.len(), 2, "{cmps:?}");
    assert_eq!(cmps[1], (Width::W32, 100_000));
    let first = find_write(&trace, regs::hpet_tn_cmp(1).offset, |_| true).unwrap();
    let start = trace
        .iter()
        .rposition(|a| matches!(a, Access::Write { offset, value, .. } if *offset == regs::HPET_CFG.offset && value & 1 == 1))
        .unwrap();
    assert!(stop < tcfg && tcfg < first && first < start, "order");
    assert_eq!(
        sim.now().since(t_start),
        us(1),
        "udelay(1) between the comparator writes"
    );
    assert_eq!(sim.with_device(|m, _| m.stats().setval_writes), 1);
    assert_eq!(sim.with_device(|m, _| m.period(1)), 100_000);
    assert!(!t1.cfg().is_set(TnCfg::SETVAL), "SETVAL self-clears");

    // Cadence: one match per millisecond.
    sim.advance(us(500));
    assert_eq!(sim.with_device(|m, _| m.fired(1)), 0);
    sim.advance(us(600));
    assert_eq!(sim.with_device(|m, _| m.fired(1)), 1);
    assert!(t1.is_pending());
    t1.ack();
    sim.advance(ms(5));
    assert_eq!(sim.with_device(|m, _| m.fired(1)), 6);
    assert_eq!(sim.asserted_vectors(), vec![8], "legacy: timer 1 is IRQ8");
    t1.shutdown();
    assert!(!t1.cfg().is_set(TnCfg::ENABLE));
    t1.ack();
    let fired = sim.with_device(|m, _| m.fired(1));
    sim.advance(ms(5));
    // The comparator keeps matching but no interrupt is raised.
    assert!(!sim.irq_asserted());
    assert!(sim.with_device(|m, _| m.fired(1)) > fired);
}

#[test]
fn periodic_rejects_bad_periods_and_missing_capability() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t1 = timer(&sim, &ctrl, 1);
    assert!(matches!(
        sim.run(t1.set_state_periodic(&sim, 100)),
        Err(Error::Invalid(Invalid::Period {
            period_ns: 100,
            ticks: 10
        }))
    ));
    assert!(matches!(
        sim.run(t1.set_state_periodic(&sim, 30_000_000_000)),
        Err(Error::Invalid(Invalid::Period { .. }))
    ));
    // Max legal: 0x7fffffff ticks = 21.47 s.
    assert!(sim.run(t1.set_state_periodic(&sim, 21_474_836_470)).is_ok());

    let (sim, mut ctrl) = world(ModelConfig {
        periodic_cap: false,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mut t1 = timer(&sim, &ctrl, 1);
    assert!(matches!(
        sim.run(t1.set_state_periodic(&sim, 1_000_000)),
        Err(Error::Unsupported(Unsupported::NoPeriodic(1)))
    ));
    // "Legacy horrors": timer 0 is assumed periodic anyway.
    let mut t0 = timer(&sim, &ctrl, 0);
    assert!(sim.run(t0.set_state_periodic(&sim, 1_000_000)).is_ok());
    let mut cfg = pure_hpet::Config::default_x86();
    cfg.legacy_assume_periodic = false;
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            periodic_cap: false,
            ..ModelConfig::default()
        },
        &cfg,
    );
    bring_up(&sim, &mut ctrl);
    let mut t0 = timer(&sim, &ctrl, 0);
    assert!(matches!(
        sim.run(t0.set_state_periodic(&sim, 1_000_000)),
        Err(Error::Unsupported(Unsupported::NoPeriodic(0)))
    ));
}

#[test]
fn oneshot_after_periodic_clears_periodic() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t2 = timer(&sim, &ctrl, 2);
    sim.run(t2.set_state_periodic(&sim, 1_000_000)).unwrap();
    assert!(t2.cfg().is_set(TnCfg::PERIODIC));
    t2.set_state_oneshot();
    let c = t2.cfg();
    assert!(!c.is_set(TnCfg::PERIODIC) && c.is_set(TnCfg::ENABLE) && c.is_set(TnCfg::BIT32));
}

#[test]
fn ioapic_routing_checks_the_capability_mask() {
    let mut cfg = pure_hpet::Config::default_x86();
    cfg.legacy_routing = false;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    bring_up(&sim, &mut ctrl);
    let mut t2 = timer(&sim, &ctrl, 2);
    t2.set_route(Route::IoApic(23)).unwrap();
    assert_eq!(t2.route(), Route::IoApic(23));
    assert_eq!(t2.cfg().get(TnCfg::ROUTE), 23);
    assert!(matches!(
        t2.set_route(Route::IoApic(5)),
        Err(Error::Invalid(Invalid::Route(5)))
    ));
    assert!(matches!(
        t2.set_route(Route::IoApic(40)),
        Err(Error::Invalid(Invalid::Route(40)))
    ));
    assert_eq!(
        t2.route(),
        Route::IoApic(23),
        "a rejected route changes nothing"
    );
    t2.set_trigger(Trigger::Level);
    t2.set_state_oneshot();
    t2.set_next_event(1000).unwrap();
    sim.advance(us(20));
    assert_eq!(sim.asserted_vectors(), vec![23]);
    // Edge mode: no status bit, a pulse on the tick that fires.
    t2.ack();
    t2.set_trigger(Trigger::Edge);
    t2.set_next_event(1000).unwrap();
    sim.advance(us(20));
    assert!(!t2.is_pending());
    assert_eq!(sim.with_device(|m, _| m.fired(2)), 2);
}

#[test]
fn fsb_route_is_written_data_then_address() {
    let (sim, mut ctrl) = world(ModelConfig {
        fsb_cap: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mut t2 = timer(&sim, &ctrl, 2);
    assert!(t2.caps().fsb);
    let msi = FsbRoute {
        address: 0xfee0_0000,
        data: 0x4031,
    };
    sim.clear_trace();
    t2.set_route(Route::Fsb(msi)).unwrap();
    let trace = sim.trace();
    let d = find_write(&trace, regs::hpet_tn_route(2).offset, |v| v == 0x4031).unwrap();
    let a = find_write(&trace, regs::hpet_tn_route_addr(2).offset, |v| {
        v == 0xfee0_0000
    })
    .unwrap();
    let f = find_write(&trace, regs::hpet_tn_cfg(2).offset, |v| v & 0x4000 != 0).unwrap();
    assert!(d < a && a < f, "hpet_msi_write order, then FSB enable");
    assert_eq!(t2.route(), Route::Fsb(msi));
    assert_eq!(sim.with_device(|m, _| m.fsb_route(2)), msi.encode());
    // mask / unmask
    t2.unmask().unwrap();
    assert!(t2.cfg().is_set(TnCfg::ENABLE) && t2.cfg().is_set(TnCfg::FSB));
    t2.mask();
    assert!(!t2.cfg().is_set(TnCfg::ENABLE) && !t2.cfg().is_set(TnCfg::FSB));
    t2.unmask().unwrap();
    t2.set_trigger(Trigger::Level);
    // hpet_clkevt_set_state_oneshot(): 32-bit mode, so the comparator's
    // all-ones reset high dword does not push the match out of reach.
    t2.set_state_oneshot();
    t2.set_next_event(1000).unwrap();
    sim.advance(us(20));
    assert_eq!(sim.asserted_vectors(), vec![0x31], "the MSI vector");

    // Without FSB_CAP the route is refused.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t2 = timer(&sim, &ctrl, 2);
    assert!(matches!(
        t2.set_route(Route::Fsb(msi)),
        Err(Error::Unsupported(Unsupported::NoFsb(2)))
    ));
    assert!(matches!(
        t2.unmask(),
        Err(Error::Unsupported(Unsupported::NoFsb(2)))
    ));
}

#[test]
fn timer_ref_borrows_the_controller_handle() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t = ctrl.timer_ref(1).unwrap();
    t.set_state_oneshot();
    assert!(t.set_next_event(5000).is_ok());
    assert!(matches!(
        ctrl.timer_ref(7),
        Err(Error::Invalid(Invalid::Timer(7)))
    ));
    assert_eq!(ctrl.boot_timer_cfg(1).unwrap().get(TnCfg::ROUTE), 0);
}

#[test]
fn comparator_32bit_mode_wraps_at_32_bits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // Counter near the 32-bit wrap; a 32-bit-mode timer must fire across it.
    ctrl.stop_counter();
    sim.mmio().write(regs::HPET_COUNTER, 0xffff_0000);
    sim.mmio().write(regs::HPET_COUNTER_HI, 0);
    ctrl.start_counter();
    let mut t0 = timer(&sim, &ctrl, 0);
    t0.set_trigger(Trigger::Level);
    t0.set_state_oneshot();
    t0.set_next_event(0x2_0000).unwrap(); // wraps to 0x1_0000
    assert_eq!(t0.comparator(), 0x1_0000);
    sim.advance(us(1300)); // 130000 ticks > 0x20000 = 131072? no: 0x20000 = 131072 ticks = 1310.72 us
    assert!(!t0.is_pending());
    sim.advance(us(20));
    assert!(t0.is_pending());
}
