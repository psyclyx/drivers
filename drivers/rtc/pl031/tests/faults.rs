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
    let now = rtc.read_time().unwrap().to_secs();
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

/// Fault sweep findings: a departed cell's all-ones words used to come
/// back as data (2106-02-07 from `DR`, an alarm both enabled and pending,
/// every interrupt cause at once, the counter "enabled").
#[test]
fn vanished_cell_is_gone_everywhere_after_attach() {
    for v in [Variant::Arm, Variant::StV1, Variant::StV2] {
        let (sim, rtc) = world(v);
        bring_up(&rtc);
        sim.with_device(|m, _| m.vanish());
        assert_eq!(rtc.read_time(), Err(Error::Gone), "{v:?}");
        assert_eq!(rtc.read_alarm(), Err(Error::Gone), "{v:?}");
        assert_eq!(rtc.enable(), Err(Error::Gone), "{v:?}");
        assert_eq!(rtc.is_enabled(), Err(Error::Gone), "{v:?}");
        assert_eq!(rtc.alarm_irq_enable(true), Err(Error::Gone), "{v:?}");
        // The IRQ path: `IRQ_NONE`, and nothing written.
        let before = sim.trace().len();
        assert!(!rtc.take_irq().alarm(), "{v:?}");
        assert_eq!(sim.trace().len(), before + 1, "{v:?}: one MIS read");
    }
}

#[test]
fn an_all_ones_counter_on_a_live_cell_is_a_time() {
    // 0xffff_ffff is 2106-02-07 06:28:15: valid on ARM, confirmed by CR.
    let (_sim, rtc) = world(Variant::Arm);
    bring_up(&rtc);
    rtc.set_time(&RtcTime::from_secs(i64::from(u32::MAX)))
        .unwrap();
    assert_eq!(rtc.read_time().unwrap().to_secs(), i64::from(u32::MAX));
}
