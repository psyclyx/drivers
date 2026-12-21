//! Virtual-time CPU clocks, clock-domain waits and resource checks.
use exynos_mct::{
    Config, Controller, Error, Fault, Invalid, Mode, Rate, State, Wait,
    regs::{
        EXYNOS_MCT_COMP_ENABLE, EXYNOS_MCT_COMP_PERIOD, EXYNOS_MCT_MCT_CFG,
        EXYNOS_MCT_MCT_FRC_ENABLE, STRIDE,
    },
    wire::required_span,
};
use exynos_mct_model::{Injection, Model, ModelConfig};
use hw::{
    Mmio,
    time::{ms, ns, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, trace};
#[test]
fn independent_timers() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0xe00, 0x801)).unwrap();
    h.run(c.start(&h)).unwrap();
    let clock = c.counter().unwrap();
    assert_eq!(clock.hz(), 8_000_000);
    let mut bank = c.comparators().unwrap();
    assert_eq!(bank.iter().flatten().count(), 2);
    let mut a = bank[0].take().unwrap();
    let mut z = bank[11].take().unwrap();
    let periodic = a.irq_handle();
    let once = z.irq_handle();
    assert_eq!(z.number(), 11);
    h.run(a.set_periodic(&h, 1000)).unwrap();
    h.run(z.set_next_event_ns(&h, 1_500_000)).unwrap();
    h.advance(us(999));
    assert!(!h.irq_asserted());
    h.advance(us(1));
    assert_eq!(periodic.take_irq(), Ok(Some(0)));
    assert!(!h.irq_asserted());
    h.advance(us(500));
    assert!(!z.enabled().unwrap());
    assert!(a.enabled().unwrap());
    assert_eq!(periodic.take_irq(), Ok(None));
    h.advance(us(500));
    assert_eq!(h.with_device(|d, _| d.irqs()), 0x801);
    assert_eq!(once.take_irq(), Ok(Some(11)));
    assert!(h.irq_asserted());
    assert_eq!(periodic.take_irq(), Ok(Some(0)));
    assert!(!h.irq_asserted());
    assert_eq!(clock.now_ns(), Ok(2_000_000));
    h.advance(us(4050));
    assert_eq!(periodic.take_irq(), Ok(Some(0)));
    h.advance(us(949));
    assert!(!h.irq_asserted());
    h.advance(us(1));
    assert!(h.irq_asserted());
    h.run(a.shutdown(&h)).unwrap();
    assert!(!h.irq_asserted());
    let records = h.records();
    assert_eq!(
        trace::count_writes(&records, EXYNOS_MCT_COMP_ENABLE.at(1, STRIDE).offset),
        0
    );
    h.run(c.stop(&h)).unwrap();
    assert_eq!(clock.low(), Err(Error::Device(Fault::Stopped)));
}
#[test]
fn resource_bounds() {
    let h = Sim::new(Model::default(), DMA_BASE);
    for (span, mask) in [(0x800, 0x40), (0xe00, 0x1000), (0x12c, 0)] {
        assert!(matches!(
            Controller::new(h.mmio(), Config::v3(24_000_000, span, mask)),
            Err(Error::Invalid(Invalid::Mapping))
        ));
    }
    assert!(Controller::new(h.mmio(), Config::v3(24_000_000, 0x800, 0x3f)).is_ok());
    assert_eq!(h.records().len(), 0);
    assert_eq!(required_span(0x800), Some(0xd1c));
}
#[test]
fn clocksource_handoff() {
    let cfg = ModelConfig {
        initial: u64::from(u32::MAX),
        divider: 1,
        active: true,
        ..ModelConfig::default()
    };
    let h = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0x130, 0)).unwrap();
    let boot = h.run(c.start(&h)).unwrap();
    assert!(boot.active);
    assert_eq!(boot.divider, 1);
    let clock = c.counter().unwrap();
    assert_eq!(clock.low(), Ok(u32::MAX));
    h.with_device(|d, _| d.inject(Some(Injection::Rollover)));
    assert_eq!(clock.count(), Ok(1 << 32));
    h.with_device(|d, _| d.inject(Some(Injection::Unstable)));
    assert_eq!(clock.count(), Err(Error::Device(Fault::Unstable)));
    h.with_device(|d, _| d.inject(None));
    h.run(c.stop(&h)).unwrap();
    assert_eq!(h.mmio().read(EXYNOS_MCT_MCT_FRC_ENABLE), 1);
    assert_eq!(h.mmio().read(EXYNOS_MCT_MCT_CFG), 1);
}
#[test]
fn resume_and_replacement() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0xe00, 0x801)).unwrap();
    h.run(c.start(&h)).unwrap();
    let mut event = c.comparators().unwrap()[0].take().unwrap();
    h.run(event.set_periodic(&h, 1000)).unwrap();
    h.advance(us(500));
    assert_eq!(
        h.run(event.arm(&h, 14, Mode::Once)),
        Err(Error::Invalid(Invalid::Period))
    );
    h.advance(us(500));
    assert!(h.irq_asserted());
    h.run(event.arm(&h, 16, Mode::Once)).unwrap();
    assert!(!h.irq_asserted());
    h.advance(ns(1999));
    assert!(!h.irq_asserted());
    h.advance(ns(1));
    assert!(h.irq_asserted());
    h.run(c.suspend(&h)).unwrap();
    assert!(!h.irq_asserted());
    assert_eq!(c.state(), State::Suspended);
    h.with_device(|d, _| d.inject(Some(Injection::LoseContext)));
    h.run(c.resume(&h)).unwrap();
    let mut event = c.comparators().unwrap()[0].take().unwrap();
    let irq = event.irq_handle();
    h.run(event.resume(&h, 100)).unwrap();
    h.advance(ms(10));
    assert_eq!(irq.take_irq(), Ok(Some(0)));
    h.advance(ms(20));
    assert!(!h.irq_asserted());
}
#[test]
fn crosses_clock_domain() {
    let h = Sim::new(
        Model::new(ModelConfig {
            latency: us(3),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0x800, 1)).unwrap();
    h.run(c.start(&h)).unwrap();
    let mut event = c.comparators().unwrap()[0].take().unwrap();
    let now = h.now();
    h.run(event.set_periodic(&h, 1000)).unwrap();
    assert_eq!(h.now().since(now), us(3));
    h.advance(ms(1));
    assert!(h.irq_asserted());
    h.run(event.shutdown(&h)).unwrap();
    assert_eq!(h.now().since(now), us(1006));
    assert!(!h.irq_asserted());
}
#[test]
fn stalls_and_recovers() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::v3(24_000_000, 0xe00, 0x801)).unwrap();
    h.run(c.start(&h)).unwrap();
    let mut event = c.comparators().unwrap()[0].take().unwrap();
    h.with_device(|d, _| d.inject(Some(Injection::Lock(EXYNOS_MCT_COMP_PERIOD.offset))));
    assert_eq!(
        h.run(event.set_periodic(&h, 1000)),
        Err(Error::Device(Fault::Readback(
            EXYNOS_MCT_COMP_PERIOD.offset
        )))
    );
    h.with_device(|d, _| d.inject(Some(Injection::Lock(EXYNOS_MCT_COMP_ENABLE.offset))));
    assert!(matches!(
        h.run_within(ms(2), event.set_periodic(&h, 1000)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Enable(0),
            ..
        }))
    ));
    h.with_device(|d, _| d.inject(None));
    h.run(event.set_periodic(&h, 1000)).unwrap();
    h.with_device(|d, _| d.inject(Some(Injection::Lock(EXYNOS_MCT_COMP_ENABLE.offset))));
    assert!(matches!(
        h.run_within(ms(2), c.stop(&h)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Disable(0),
            ..
        }))
    ));
    assert_eq!(c.state(), State::Changing);
    h.with_device(|d, _| d.inject(None));
    h.run(c.stop(&h)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn rates() {
    for (fin, rtc, div) in [
        (0, 32768, 3),
        (1, 32768, 3),
        (1, 0, 1),
        (1, 1, 0),
        (10_000, 32768, 257),
    ] {
        assert_eq!(
            Rate::new(fin, rtc, div),
            Err(Error::Invalid(Invalid::Clock))
        );
    }
    let rate = Rate::new(24_000_000, 32768, 3).unwrap();
    assert_eq!((rate.incr, rate.compensate), (245, 86));
    assert_eq!(rate.cycles(1874), Ok(15));
    assert!(rate.cycles(u64::MAX).is_err());
    assert!(rate.periodic(0).is_err());
    assert_eq!(Rate::new(32768, 32768, 1).unwrap().compensate, 0);
}
proptest! {
#[test]
fn compensation(fin_hz in 256..=u32::MAX,rtc_hz in 1..=100_000u32,div in 1..=256u16){
let r=Rate::new(fin_hz,rtc_hz,div).unwrap();
prop_assert_eq!(r.hz,fin_hz/u32::from(div));
prop_assert_eq!(r.cfg,0x100+u32::from(div)-1);
let rtc=u128::from(rtc_hz);
let hz=u128::from(r.hz);
prop_assert_eq!(u128::from(r.incr),hz.div_ceil(rtc));
let nearest=(100*hz+rtc/2)/rtc;
prop_assert_eq!(u128::from(r.compensate),(100-nearest%100)%100);
}
#[test]
fn span(mask in 0..0x1000u16){
let span=(0..12).filter(|n|mask&(1<<n)!=0).map(|n|0x21c+0x100*n).max().unwrap_or(0x130);
prop_assert_eq!(required_span(mask),Some(span));
}
}
