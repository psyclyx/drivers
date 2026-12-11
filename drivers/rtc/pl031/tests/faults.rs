//! Faults: a cell that is not there, a page that is not a PL031, a dead
//! alarm comparator.

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod common;

use common::*;
use hw::wait::wait_for;
use pl031::quirks::Variant;
use pl031::{Config, DateTime, Error, Rtc};
use pl031_model::{Fault, ModelConfig, RtcModel};
use sim::{BusAddr, FlatRegs, Sim};

#[test]
fn vanished_cell_is_gone() {
    let sim = Sim::new(RtcModel::new(ModelConfig::default()), BusAddr(0));
    let cfg = Config::for_regs(&sim.mmio()).unwrap();
    sim.with_device(|m, _| m.vanish());
    assert!(
        Config::for_regs(&sim.mmio()).is_none(),
        "all ones is no PrimeCell"
    );
    assert!(matches!(
        Rtc::new(sim.mmio(), cfg),
        Err(Error::ControllerGone)
    ));
}

#[test]
fn not_a_pl031() {
    let sim = Sim::new(FlatRegs::new(0x1000), BusAddr(0));
    assert!(Config::for_regs(&sim.mmio()).is_none(), "zero PCellID");
}

#[test]
fn dead_alarm_times_out() {
    let (sim, rtc) = world(Variant::Arm);
    bring_up(&rtc);
    sim.with_device(|m, _| m.inject(Fault::AlarmNeverFires));
    let now = rtc.read_time().to_secs();
    rtc.set_alarm(&DateTime::from_secs(now + 1), true).unwrap();
    let r = sim.run(wait_for(&sim, secs(5), ms(100), || {
        rtc.irq_pending().then_some(())
    }));
    assert!(r.is_err());
    assert!(!rtc.handle_irq());
    assert!(sim.now() >= hw::Instant::from_nanos(5_000_000_000));
}
