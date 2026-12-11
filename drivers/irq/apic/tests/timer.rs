//! The local APIC timer: calibration, one-shot, periodic, TSC-deadline,
//! shutdown.

mod common;

use core::time::Duration;

use apic::regs::{APIC_LVTT, APIC_TDCR, APIC_TMICT};
use apic::{Config, Invalid, NoMsr, Timer, TimerMode, Unsupported};
use apic_model::{ModelConfig, ModelMsr};
use common::*;
use hw::{Fence, Instant};
use sim::Access;

fn no_deadline(c: Config) -> Config {
    Config {
        tsc_deadline: false,
        ..c
    }
}

#[test]
fn calibrate_measures_the_bus_clock() {
    let mut w = world_with(
        ModelConfig::default(),
        no_deadline(config(&ModelConfig::default())),
    );
    bring_up(&mut w);
    let mut t = Timer::new(w.apic.regs(), NoMsr, &w.cfg, true);
    let hz = w
        .sim
        .run(t.calibrate(&w.sim, w.cfg.timeouts.calibration))
        .unwrap();
    assert_eq!(hz, 1_000_000_000);
    assert_eq!(t.input_hz(), Some(1_000_000_000));
    assert_eq!(t.count_hz(), Some(62_500_000));
    assert!(w.sim.now() >= Instant::from_nanos(100_000_000));
    let tr = w.sim.trace();
    // __setup_APIC_LVTT(0xffffffff, 0, 0): masked periodic, /16, TMICT.
    let lvtt = find_write(&tr, APIC_LVTT.offset, |v| v == 0x3_00ec).unwrap();
    let tdcr = find_write(&tr, APIC_TDCR.offset, |v| v == 3).unwrap();
    let tmict = find_write(&tr, APIC_TMICT.offset, |v| v == 0x0fff_ffff).unwrap();
    assert!(lvtt < tdcr && tdcr < tmict);
    // Shut down afterwards.
    assert_eq!(writes(&tr, APIC_TMICT.offset).last().unwrap().1, 0);
    assert!(t.lvtt().is_set(apic::regs::Lvt::MASKED));
    assert_eq!(t.mode(), TimerMode::Off);
    assert!(!t.is_pending(), "masked: nothing requested");
}

#[test]
fn too_slow_a_clock_is_refused() {
    let model = ModelConfig {
        bus_hz: 500_000,
        ..ModelConfig::default()
    };
    let mut w = world_with(model, no_deadline(config(&model)));
    bring_up(&mut w);
    let mut t = Timer::new(w.apic.regs(), NoMsr, &w.cfg, true);
    let r = w.sim.run(t.calibrate(&w.sim, Duration::from_millis(100)));
    assert_eq!(r, Err(Unsupported::TimerTooSlow { hz: 500_000 }.into()));
    assert!(format!("{}", r.unwrap_err()).contains("too slow"));
}

#[test]
fn one_shot_fires_once_after_delta() {
    let mut w = world_with(
        ModelConfig::default(),
        Config {
            timer_hz: Some(1_000_000_000),
            ..no_deadline(config(&ModelConfig::default()))
        },
    );
    bring_up(&mut w);
    let mut t = Timer::new(w.apic.regs(), NoMsr, &w.cfg, true);
    t.set_state_oneshot(&w.sim);
    assert_eq!(t.lvtt().0, 0xec);
    assert_eq!(t.mode(), TimerMode::OneShot);
    let delta = t.ns_to_delta(1_000_000).unwrap();
    assert_eq!(delta, 62_500);
    t.set_next_event(delta);
    w.sim.advance(Duration::from_micros(999));
    assert!(!t.is_pending());
    assert!(t.current_count() > 0);
    w.sim.advance(Duration::from_micros(2));
    assert!(t.is_pending());
    assert_eq!(t.current_count(), 0);
    assert_eq!(accept(&w.sim, 0), Some(0xec));
    w.apic.eoi();
    w.sim.advance(Duration::from_millis(5));
    assert!(!t.is_pending(), "one shot only");
    // Re-arm, then shut down before it fires.
    t.set_next_event(delta);
    t.shutdown(&w.sim);
    let ev = w.sim.events();
    assert!(
        ev.iter().any(|e| e == "apic: Off -> OneShot (Running)"),
        "{ev:?}"
    );
    assert!(
        ev.iter().any(|e| e == "apic: OneShot -> Off (Stopped)"),
        "{ev:?}"
    );
    w.sim.advance(Duration::from_millis(5));
    assert!(!t.is_pending());
    assert!(t.lvtt().is_set(apic::regs::Lvt::MASKED));
}

#[test]
fn periodic_reloads() {
    let mut w = world_with(
        ModelConfig::default(),
        Config {
            timer_hz: Some(1_000_000_000),
            ..no_deadline(config(&ModelConfig::default()))
        },
    );
    bring_up(&mut w);
    let mut t = Timer::new(w.apic.regs(), NoMsr, &w.cfg, true);
    assert_eq!(
        t.set_state_periodic(&w.sim, 10),
        Err(Invalid::ZeroCount.into())
    );
    let tmict = t.set_state_periodic(&w.sim, 1_000_000).unwrap();
    assert_eq!(tmict, 62_500);
    assert_eq!(t.lvtt().0, 0x2_00ec);
    for _ in 0..5 {
        w.sim.advance(Duration::from_millis(1));
        assert!(t.is_pending());
        assert_eq!(accept(&w.sim, 0), Some(0xec));
        w.apic.eoi();
    }
    t.shutdown(&w.sim);
    w.sim.advance(Duration::from_millis(3));
    assert!(!t.is_pending());
}

#[test]
fn tsc_deadline_mode() {
    let mut w = world(ModelConfig::default());
    assert!(w.cfg.tsc_deadline);
    bring_up(&mut w);
    let msr = ModelMsr::new(&w.sim, 0);
    let mut t = Timer::new(w.apic.regs(), &msr, &w.cfg, true);
    assert!(t.uses_deadline());
    t.set_state_oneshot(&w.sim);
    assert_eq!(t.mode(), TimerMode::TscDeadline);
    assert_eq!(t.lvtt().0, 0x4_00ec);
    // The mfence after the LVTT write, and no divide/TMICT writes.
    let tr = w.sim.trace();
    let lvtt = find_write(&tr, APIC_LVTT.offset, |v| v == 0x4_00ec).unwrap();
    assert_eq!(tr[lvtt + 1], Access::Fence(Fence::Full));
    assert_eq!(count_writes(&tr, APIC_TDCR.offset), 0);
    // 2 GHz TSC: delta 250_000 × 8 = 2M cycles = 1 ms.
    let start = w.sim.with_device(|m, _| m.tsc());
    t.set_next_deadline(250_000);
    let armed = w.sim.with_device(|m, _| m.tsc_deadline(0));
    assert_eq!(armed, start + 2_000_000);
    w.sim.advance(Duration::from_micros(990));
    assert!(!t.is_pending());
    w.sim.advance(Duration::from_micros(20));
    assert!(t.is_pending());
    assert_eq!(
        w.sim.with_device(|m, _| m.tsc_deadline(0)),
        0,
        "disarmed after firing"
    );
    assert_eq!(accept(&w.sim, 0), Some(0xec));
    w.apic.eoi();
    // Absolute arm, then shutdown zeroes the MSR.
    let now = w.sim.with_device(|m, _| m.tsc());
    t.arm_deadline(now + 1_000_000);
    t.shutdown(&w.sim);
    assert_eq!(w.sim.with_device(|m, _| m.tsc_deadline(0)), 0);
    w.sim.advance(Duration::from_millis(2));
    assert!(!t.is_pending());
    assert_eq!(w.sim.with_device(|m, _| m.gp_faults(0)), 0);
}

#[test]
fn deadline_timer_over_x2apic() {
    let w = world_x2(ModelConfig::default(), 0);
    w.apic.setup(&w.sim).unwrap();
    let mut t = Timer::new(w.apic.regs(), &w.msr, &w.cfg, w.apic.is_integrated());
    t.set_state_oneshot(&w.sim);
    t.set_next_deadline(1000);
    w.sim.advance(Duration::from_micros(5));
    assert!(t.is_pending());
    // Calibration still works in deadline mode (periodic count-down).
    let hz = w
        .sim
        .run(t.calibrate(&w.sim, Duration::from_millis(10)))
        .unwrap();
    assert_eq!(hz, 1_000_000_000);
    assert_eq!(w.sim.with_device(|m, _| m.gp_faults(0)), 0);
}
