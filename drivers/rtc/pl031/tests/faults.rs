//! Faults: a cell that is not there, a page that is not a PL031, a dead
//! alarm comparator.

mod common;

use common::*;
use pl031::quirks::Variant;
use pl031::{Config, Controller, Error, RtcTime};
use pl031_model::{Fault, ModelConfig, RtcModel};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn vanished_cell_is_gone() {
    let sim = Sim::new(RtcModel::new(ModelConfig::default()), DMA_BASE);
    let cfg = pl031::AmbaId::read_from(&sim.mmio())
        .and_then(Config::for_amba)
        .unwrap();
    sim.with_device(|m, _| m.vanish());
    assert!(
        pl031::AmbaId::read_from(&sim.mmio())
            .and_then(Config::for_amba)
            .is_none(),
        "all ones is no PrimeCell"
    );
    assert!(matches!(Controller::new(sim.mmio(), cfg), Err(Error::Gone)));
}

#[test]
fn not_a_pl031() {
    let sim = Sim::new(FlatRegs::new(0x1000), DMA_BASE);
    assert!(
        pl031::AmbaId::read_from(&sim.mmio())
            .and_then(Config::for_amba)
            .is_none(),
        "zero PCellID"
    );
}

#[test]
fn dead_alarm_times_out() {
    let (sim, rtc) = world(Variant::Arm);
    bring_up(&rtc);
    sim.with_device(|m, _| m.inject(Fault::AlarmNeverFires));
    let now = rtc.read_time().to_secs();
    rtc.set_alarm(&RtcTime::from_secs(now + 1), true).unwrap();
    let mut fired = false;
    for _ in 0..50 {
        sim.advance(ms(100));
        fired |= rtc.irq_status().alarm();
    }
    assert!(!fired);
    assert!(!rtc.take_irq().alarm());
    assert!(sim.now() >= hw::Instant::from_nanos(5_000_000_000));
}
