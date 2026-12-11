//! Fault injection: the block misbehaves and the driver reports it with
//! the right error, within Linux's bounds.

mod common;

use common::*;
use hpet::regs::HPET_COUNTER;
use hpet::{Config, Controller, Error, Timeouts, Wait};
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

// Fault sweep findings (`tests/audit.rs`): a block that leaves part-way.

#[test]
fn leaving_between_id_and_period_is_gone_not_a_bad_period() {
    // Was `Unsupported(Period(0xffffffff))`.
    let (sim, _) = world(ModelConfig::default());
    let m = probe::fault::Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 1 });
    assert!(matches!(
        Controller::new(&m, Config::LINUX),
        Err(Error::Gone)
    ));
}

#[test]
fn leaving_during_the_timer_walk_is_gone_not_garbage_caps() {
    // Was Ok with timer capabilities decoded from all ones.
    let (sim, _) = world(ModelConfig::default());
    let m = probe::fault::Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 4 });
    assert!(matches!(
        Controller::new(&m, Config::LINUX),
        Err(Error::Gone)
    ));
}

#[test]
fn leaving_after_the_first_counter_read_is_gone_at_once() {
    // Was Ok: the all-ones polls differed from the first count, so a block
    // that left after the restart "counted".
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let first_count = sim
        .trace()
        .iter()
        .position(
            |a| matches!(a, sim::Access::Read { offset, .. } if *offset == HPET_COUNTER.offset),
        )
        .unwrap() as u64;
    // Attach (on `world`'s mmio) made accesses the trace also holds, and
    // a fresh controller repeats them, so the index carries over.
    let (sim, _) = world(ModelConfig::default());
    let m = probe::fault::Faulty::new(
        sim.mmio(),
        probe::fault::GoneAfter {
            accesses: first_count + 1,
        },
    );
    let mut c = Controller::new(&m, Config::LINUX).unwrap();
    let t0 = sim.now();
    assert_eq!(sim.run(c.enable(&sim)), Err(Error::Gone));
    assert!(sim.now().since(t0) <= Timeouts::LINUX.counting.poll * 2);
    assert_eq!(c.state(), hpet::State::Failed);
}
