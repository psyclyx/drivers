//! Virtual-time watchdog lifecycle.
use hw::{
    Fence,
    time::{ms, s, us},
};
use proptest::prelude::*;
use qcom_wdt::{
    Action, Config, Controller, Error, Fault, Invalid, Limits, State, Suspend, Timeouts,
    regs::{COUNT_MASK, UNMASKED_INT_EN, WDT_HZ, WDT0_BARK_TIME, WDT0_EN, WDT0_RST},
    wire::threshold,
};
use qcom_wdt_model::{Injection, Model, ModelConfig};
use sim::{DMA_BASE, Sim, trace};
use watchdog::Round;
#[test]
fn firmware_and_boot_cause() {
    let cfg = Config::APSS;
    let h = Sim::new(
        Model::new(ModelConfig {
            control: 0x11,
            limits: cfg.limits().unwrap(),
            prior_reset: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), cfg).unwrap();
    let snapshot = c.start(&h).unwrap();
    assert!(snapshot.enabled() && snapshot.reset_cause());
    assert_eq!(snapshot.control, 0x11);
    let t = h.records();
    assert_eq!(trace::count_writes(&t, WDT0_EN.offset), 0);
    assert_eq!(trace::count_writes(&t, WDT0_RST.offset), 1);
    assert_eq!(trace::fences(&t).filter(|v| v.1 == Fence::Full).count(), 1);
    c.stop(&h).unwrap();
    assert_eq!(c.snapshot().unwrap().control, 0x10);
}
#[test]
fn liveness_bark_and_stale_irq() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
    let irq = c.irq_handle();
    c.start(&h).unwrap();
    h.advance(ms(9360));
    let mut round = Round::new(2, 0xff, 0xf0, true);
    round.acknowledge(2, 15, false);
    assert!(!round.service(&mut c, &h).unwrap());
    h.advance(ms(1639));
    assert!(!h.irq_asserted());
    h.advance(ms(1));
    assert!(h.irq_asserted());
    let warning = irq.take_irq().unwrap().unwrap();
    assert_eq!(warning.elapsed(), WDT_HZ * 11);
    assert_eq!(warning.remaining(WDT_HZ), Some(s(3)));
    assert!(c.on_irq(&h, warning, Action::Report).unwrap());
    assert!(h.irq_asserted());
    round.acknowledge(2, 0, true);
    assert!(round.service(&mut c, &h).unwrap());
    assert!(!c.on_irq(&h, warning, Action::Restart).unwrap());
    assert_eq!(c.state(), State::Armed);
    assert!(!h.irq_asserted());
    h.advance(s(14));
    assert!(c.snapshot().unwrap().reset_cause());
    assert_eq!(h.with_device(|d, _| d.resets), 1);
    assert_eq!(c.ping(&h), Err(Fault::Disabled.into()));
}
#[test]
fn sleep_resume_and_power_loss() {
    for suspend in [Suspend::Pause, Suspend::Wake] {
        let h = Sim::new(Model::default(), DMA_BASE);
        let mut c = Controller::new(
            h.mmio(),
            Config {
                suspend,
                ..Config::APSS
            },
        )
        .unwrap();
        c.start(&h).unwrap();
        c.suspend(&h).unwrap();
        assert_eq!(c.ping(&h), Err(Invalid::State.into()));
        h.advance(s(12));
        assert_eq!(h.irq_asserted(), suspend == Suspend::Wake);
        c.resume(&h).unwrap();
        assert_eq!(c.snapshot().unwrap().elapsed(), 0);
        assert!(!h.irq_asserted());
        c.suspend(&h).unwrap();
        h.with_device(|d, _| d.inject(Some(Injection::LoseContext)));
        h.advance(s(20));
        c.resume(&h).unwrap();
        let sample = c.snapshot().unwrap();
        assert!(sample.enabled());
        assert_eq!(sample.limits, c.config().limits().unwrap());
        assert_eq!(
            sample.control & UNMASKED_INT_EN != 0,
            suspend == Suspend::Wake
        );
    }
}
/// linux: qcom_wdt_pet_suspend stops the counter of a wake-capable
/// watchdog as well, so a phone that sleeps for minutes does not reset.
#[test]
fn canoe_sleeps_without_a_deadline() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::SM8850).unwrap();
    c.start(&h).unwrap();
    let running = c.snapshot().unwrap();
    assert!(running.enabled() && running.control & UNMASKED_INT_EN != 0);
    c.suspend(&h).unwrap();
    assert!(!c.snapshot().unwrap().enabled());
    h.advance(s(600));
    assert!(!h.irq_asserted());
    assert!(!c.snapshot().unwrap().reset_cause());
    c.resume(&h).unwrap();
    let sample = c.snapshot().unwrap();
    assert_eq!(sample.control, running.control);
    assert_eq!(sample.limits, Config::APSS.limits().unwrap());
    assert_eq!(sample.elapsed(), 0);
    h.advance(s(11));
    assert!(h.irq_asserted());
}
#[test]
fn reset_paths() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
    c.start(&h).unwrap();
    h.advance(s(11));
    let warning = c.irq_handle().take_irq().unwrap().unwrap();
    assert!(c.on_irq(&h, warning, Action::Restart).unwrap());
    assert_eq!(c.state(), State::Restart);
    assert_eq!(c.snapshot().unwrap().limits, Limits { bark: 32, bite: 32 });
    h.advance(us(975));
    assert!(!c.snapshot().unwrap().reset_cause());
    h.advance(us(2));
    assert!(c.snapshot().unwrap().reset_cause());
    c.stop(&h).unwrap();
    c.start(&h).unwrap();
    assert_eq!(c.panic_timeout(&h, s(5)), Ok(Some(s(15))));
    assert_eq!(c.snapshot().unwrap().limits.bite, WDT_HZ * 15);
    assert_eq!(c.panic_timeout(&h, s(0)), Ok(None));
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn reject_timing_before_writes_and_retry_after_lock() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
    c.start(&h).unwrap();
    let writes = trace::count_writes(&h.records(), WDT0_EN.offset);
    assert_eq!(
        c.configure(
            &h,
            Config {
                hz: 0,
                ..Config::APSS
            }
        ),
        Err(Invalid::Timing.into())
    );
    assert_eq!(c.panic_timeout(&h, s(60)), Err(Invalid::Timing.into()));
    assert_eq!(trace::count_writes(&h.records(), WDT0_EN.offset), writes);
    let cfg = Config {
        timeouts: Timeouts {
            bark: s(10),
            ..Timeouts::LINUX
        },
        ..Config::APSS
    };
    h.with_device(|d, _| d.inject(Some(Injection::Lock(WDT0_BARK_TIME.offset))));
    assert_eq!(
        c.configure(&h, cfg),
        Err(Fault::Readback(WDT0_BARK_TIME.offset).into())
    );
    assert_eq!(c.state(), State::Changing);
    h.with_device(|d, _| d.inject(None));
    c.stop(&h).unwrap();
    c.start(&h).unwrap();
    c.configure(&h, cfg).unwrap();
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.ping(&h), Err(Error::Gone));
}
/// A OnePlus 15 refused the check right after a write, perhaps because of this.
#[test]
fn writes_that_take_a_while() {
    for reads in [1, 7, 4095] {
        let h = Sim::new(Model::default(), DMA_BASE);
        h.with_device(|d, _| d.inject(Some(Injection::Late(reads))));
        let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
        c.start(&h).unwrap();
        let limits = c.config().limits().unwrap();
        assert_eq!(c.snapshot().unwrap().limits, limits);
    }
    let h = Sim::new(Model::default(), DMA_BASE);
    h.with_device(|d, _| d.inject(Some(Injection::Late(4096))));
    let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
    assert_eq!(
        c.start(&h),
        Err(Fault::Readback(WDT0_BARK_TIME.offset).into())
    );
}
proptest! {
#[test]
fn milliseconds(hz in any::<u32>(),value in 0..80_000u64){
let cycles=value*u64::from(hz)/1000;
prop_assert_eq!(threshold(ms(value),hz),(1..=u64::from(COUNT_MASK)).contains(&cycles).then_some(cycles as u32));
}
#[test]
fn thresholds(bark in 1..33_000u64,grace in 0..10_000u64){
if let Ok(l)=Limits::new(WDT_HZ,ms(bark),ms(grace)){
prop_assert!(l.bark<=l.bite&&l.bite<=COUNT_MASK);
prop_assert_eq!(l.bark==l.bite,grace==0);
}
}
}
