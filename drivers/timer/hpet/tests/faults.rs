//! Fault injection: the block misbehaves and the driver reports it with
//! the right error, within Linux's bounds.

mod common;

use common::*;
use hpet::{Config, Error, Timeouts, Wait};
use hpet_model::{Fault, ModelConfig};
use hw::Bound;

#[test]
fn counter_not_counting_is_a_timeout() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::CounterStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.enable(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Counting,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(waited >= Timeouts::LINUX.counting.limit, "{waited:?}");
    assert!(waited < Timeouts::LINUX.counting.limit * 2, "{waited:?}");
    assert!(!ctrl.is_enabled());
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.starts_with("hpet: wait Counting timed out")),
        "{ev:?}"
    );
    assert!(
        ev.iter().any(|e| e.ends_with("-> Failed (Failed)")),
        "{ev:?}"
    );
    let msg = std::format!("{}", r.unwrap_err());
    assert!(msg.contains("counter to move"), "{msg}");
    // Fault cleared: a retry succeeds.
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.enable(&sim))
        .expect("enable after fault cleared");
}

#[test]
fn sb700_cfg_warmup_is_tolerated_within_the_bound() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    // 100 reads of all ones: hpet_cfg_working() allows 1000.
    sim.with_device(|m, _| m.inject(Fault::CfgInvalidReads(100)));
    sim.run(ctrl.enable(&sim)).expect("enable");
    assert!(ctrl.is_enabled());
    assert!(sim.now().since(hw::Instant::ZERO) >= us(100));
}

#[test]
fn cfg_never_valid_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::CfgInvalidReads(u32::MAX)));
    let t0 = sim.now();
    let r = sim.run(ctrl.enable(&sim));
    assert!(matches!(r, Err(Error::Gone)), "{r:?}");
    let waited = sim.now().since(t0);
    assert!(waited >= Timeouts::LINUX.cfg_working.limit);
    // linux: "Config register invalid. Disabling HPET" is the wait event now.
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.starts_with("hpet: wait CfgWorking timed out")),
        "{ev:?}"
    );
}

#[test]
fn vanished_block_after_attach() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.enable(&sim));
    assert!(matches!(r, Err(Error::Gone)), "{r:?}");
    assert_eq!(ctrl.read_counter(), u32::MAX);
}

#[test]
fn shortened_timeouts_are_honoured() {
    let cfg = Config {
        timeouts: Timeouts {
            counting: Bound::new(us(50), us(5)),
            ..Timeouts::LINUX
        },
        ..Config::LINUX
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::CounterStuck));
    let t0 = sim.now();
    assert!(sim.run(ctrl.enable(&sim)).is_err());
    let waited = sim.now().since(t0);
    assert!(waited >= us(50) && waited < us(100), "{waited:?}");
}

#[test]
fn errors_display() {
    let e = Error::Invalid(hpet::Invalid::Timer(9));
    assert_eq!(std::format!("{e}"), "invalid argument: no timer 9");
    assert_eq!(
        std::format!("{}", hpet::Elapsed),
        "event already elapsed (-ETIME)"
    );
    assert!(std::format!("{}", Error::Unsupported(hpet::Unsupported::Period(7))).contains("7 fs"));
    assert!(std::format!("{}", Error::Gone).contains("all ones"));
    let e: Error = hw::Waited::Gone {
        what: Wait::CfgWorking,
    }
    .into();
    assert_eq!(e, Error::Gone);
}
