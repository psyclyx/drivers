//! Faults: a frame that is not there, a zero frequency, a stuck counter.

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod common;

use arm_timer::{ArchTimer, Config, Error, MemFrame, Timer, Unsupported};
use arm_timer_model::{Fault, ModelConfig, TimerModel};
use common::*;
use hw::wait::wait_for;
use sim::{BusAddr, Sim};

#[test]
fn vanished_frame_is_gone() {
    let sim = Sim::new(TimerModel::new(ModelConfig::default()), BusAddr(0));
    sim.with_device(|m, _| m.vanish());
    let r = ArchTimer::new(
        MemFrame::new(sim.mmio()),
        Config::for_cpu(Timer::Virt, None),
    );
    assert!(matches!(r, Err(Error::ControllerGone)));
}

#[test]
fn zero_frequency_needs_an_override() {
    let sim = Sim::new(TimerModel::new(ModelConfig::default()), BusAddr(0));
    sim.with_device(|m, _| m.inject(Fault::ZeroFrequency));
    let r = ArchTimer::new(
        MemFrame::new(sim.mmio()),
        Config::for_cpu(Timer::Virt, None),
    );
    assert!(matches!(r, Err(Error::Unsupported(Unsupported::NoRate))));
    let cfg = Config {
        rate_override: Some(100_000),
        ..Config::for_cpu(Timer::Virt, None)
    };
    let timer = ArchTimer::new(MemFrame::new(sim.mmio()), cfg).unwrap();
    assert!(timer.rate_is_low(), "below 1 MHz: Linux warns");
    assert_eq!(timer.counter_width(), 56);
}

#[test]
fn stuck_counter_never_fires() {
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    sim.with_device(|m, _| m.inject(Fault::CounterStuck));
    timer.set_next_event_ns(1_000_000).unwrap();
    let r = sim.run(wait_for(&sim, ms(5), us(100), || {
        timer.is_pending().then_some(())
    }));
    assert!(r.is_err());
    assert!(!timer.handle_irq());
    assert!(sim.now() >= hw::Instant::from_nanos(5_000_000));
}
