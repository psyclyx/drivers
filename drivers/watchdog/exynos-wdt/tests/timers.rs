//! Countdown, routing, reset and failure recovery.
use exynos_wdt::{
    Cluster::{One, Zero},
    Config, Controller, Counter, Error, Fault, Invalid, Mode, Snapshot, State,
    regs::{
        S3C2410_WTCNT, S3C2410_WTCON_ENABLE, S3C2410_WTCON_INTEN, S3C2410_WTCON_RSTEN,
        S3C2410_WTDAT,
    },
};
use exynos_wdt_model::{Injection, Model, ModelConfig, STRIDE};
use hw::{
    Mmio,
    time::{ms, s},
};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, trace};
use watchdog::{Route, Router};
fn pmu() -> Sim<exynos_pmu_model::PmuModel> {
    Sim::new(
        exynos_pmu_model::PmuModel::new(exynos_pmu_model::ModelConfig { reset: 2 }),
        DMA_BASE,
    )
}
fn router(pm: &Sim<exynos_pmu_model::PmuModel>) -> impl Router + '_ {
    exynos_pmu::Controller::new(
        pm.mmio(),
        exynos_pmu_model::Firmware(pm),
        exynos_pmu_model::CONFIG,
    )
}
#[test]
fn handoff() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    pmu_route
        .set_route(
            1,
            Route {
                count: false,
                reset: true,
            },
        )
        .unwrap();
    let mut boot = ModelConfig::default();
    boot.timers[0] = Snapshot {
        control: 0x0400_0000 | S3C2410_WTCON_ENABLE | S3C2410_WTCON_INTEN,
        reload: 65535,
        remaining: 65500,
        window: 131_070,
    };
    let h = Sim::new(Model::new(boot), DMA_BASE);
    let cfg = Config::zuma(24_000_000);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    assert_eq!(c.ping(&h), Err(Error::Invalid(Invalid::State)));
    let init = c.start(&mut pmu_route, &h).unwrap();
    assert_eq!(c.detected(), Some(init));
    assert_eq!(init.primary.timer, boot.timers[0]);
    assert!(!init.primary.reset_cause);
    let companion = init.warning.unwrap();
    assert!(companion.reset_cause && companion.route.reset);
    assert_eq!(
        pmu_route.route(0).unwrap(),
        Route {
            count: true,
            reset: true
        }
    );
    assert_eq!(
        pmu_route.route(1).unwrap(),
        Route {
            count: true,
            reset: false
        }
    );
    let primary = c.snapshot(Zero).unwrap();
    assert_eq!(primary.window, u32::from(primary.reload) * 2);
    assert_eq!(primary.control & 0x0400_0005, 0x0400_0001);
    let warning = c.snapshot(One).unwrap();
    assert_eq!(warning.control & 5, S3C2410_WTCON_INTEN);
    assert_eq!(
        u32::from(warning.reload),
        u32::from(primary.reload) * 80 / 100
    );
    c.stop(&mut pmu_route, &h).unwrap();
    assert_eq!(pmu_route.route(0).unwrap(), init.primary.route);
    assert_eq!(pmu_route.route(1).unwrap(), companion.route);
    assert_eq!(c.state(), State::Stopped);
    assert!(!c.snapshot(One).unwrap().running());
    assert!(!c.snapshot(Zero).unwrap().running());
}
#[test]
fn warning_does_not_feed_primary() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config::zuma(24_000_000);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    c.start(&mut pmu_route, &h).unwrap();
    let handle = c.irq_handle();
    let deadline = c.snapshot(Zero).unwrap().time_left(cfg.hz).unwrap();
    let warning = c.snapshot(One).unwrap().time_left(cfg.hz).unwrap();
    h.advance(warning.checked_sub(ms(1)).unwrap());
    assert!(!h.irq_asserted());
    h.advance(ms(1));
    assert!(h.irq_asserted());
    assert!(h.with_device(|d, _| d.irq(One)));
    let irq = handle.take_irq(One).unwrap();
    assert!(!h.irq_asserted());
    let before = c.snapshot(Zero).unwrap().remaining;
    c.on_irq(&h, irq).unwrap();
    assert_eq!(c.snapshot(Zero).unwrap().remaining, before);
    assert_eq!(c.snapshot(One).unwrap().time_left(cfg.hz).unwrap(), warning);
    h.advance(deadline.checked_sub(warning).unwrap());
    assert_eq!(h.with_device(|d, _| d.resets(Zero)), 1);
    assert_eq!(c.ping(&h), Err(Error::Device(Fault::Disabled)));
}
#[test]
fn change_rate_and_suspend() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config::zuma(24_000_000);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    c.start(&mut pmu_route, &h).unwrap();
    h.advance(s(10));
    c.ping(&h).unwrap();
    let rec = h.records();
    assert_eq!(trace::count_writes(&rec, STRIDE + S3C2410_WTCNT.offset), 2);
    assert_eq!(trace::count_writes(&rec, S3C2410_WTCNT.offset), 2);
    h.advance(s(4));
    assert!(!h.irq_asserted());
    let next = Config::zuma(32_768);
    h.with_device(|d, _| d.set_rate(next.hz));
    c.configure(&mut pmu_route, &h, next).unwrap();
    h.advance(s(10));
    c.suspend(&h).unwrap();
    assert_eq!(c.snapshot(Zero).unwrap().time_left(next.hz), Some(s(15)));
    assert_eq!(c.ping(&h), Err(Error::Invalid(Invalid::State)));
    h.with_device(|d, _| d.inject(Some(Injection::LoseContext)));
    pmu_route.set_route(0, Route::default()).unwrap();
    c.resume(&mut pmu_route, &h).unwrap();
    assert!(pmu_route.route(0).unwrap().reset);
    h.advance(s(12));
    assert!(h.irq_asserted());
    assert_eq!(c.snapshot(Zero).unwrap().time_left(next.hz), Some(s(3)));
}
#[test]
fn interrupt_only_then_force_reset() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = Config::zuma(24_000_000);
    cfg.cluster = One;
    cfg.mode = Mode::Interrupt;
    let m = h.mmio();
    let mut c = Controller::new(m.window(STRIDE), None, cfg).unwrap();
    c.start(&mut pmu_route, &h).unwrap();
    assert!(!pmu_route.route(1).unwrap().reset);
    let handle = c.irq_handle();
    assert_eq!(handle.take_irq(Zero), Err(Error::Invalid(Invalid::Cluster)));
    h.advance(s(16));
    assert!(h.irq_asserted());
    let e = handle.take_irq(One).unwrap();
    c.on_irq(&h, e).unwrap();
    assert!(c.snapshot(One).unwrap().remaining > 0);
    assert_eq!(h.with_device(|d, _| d.resets(One)), 0);
    let duration = c.restart(&mut pmu_route, &h).unwrap();
    assert_eq!(c.state(), State::Restart);
    let reset = c.snapshot(One).unwrap();
    assert_eq!(reset.control & 5, S3C2410_WTCON_RSTEN);
    assert_eq!(reset.window, 256);
    assert!(pmu_route.route(1).unwrap().reset);
    assert_eq!(reset.time_left(cfg.hz), Some(duration));
    assert_eq!(c.ping(&h), Err(Error::Invalid(Invalid::State)));
    h.advance(duration);
    assert_eq!(h.with_device(|d, _| d.resets(One)), 1);
}
#[test]
fn both_and_reversed_roles() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = Config::zuma(24_000_000);
    cfg.cluster = One;
    cfg.mode = Mode::Both;
    let m = h.mmio();
    let mut c = Controller::new(m.window(STRIDE), Some(m.window(0)), cfg).unwrap();
    c.start(&mut pmu_route, &h).unwrap();
    assert!(pmu_route.route(1).unwrap().reset);
    assert!(!pmu_route.route(0).unwrap().reset);
    h.advance(s(16));
    let e = c.irq_handle().take_irq(One).unwrap();
    c.on_irq(&h, e).unwrap();
    assert!(!c.snapshot(One).unwrap().running());
    assert_eq!(h.with_device(|d, _| d.resets(One)), 1);
}
#[test]
fn invalid_settings_leave_watchdog_running() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config::zuma(24_000_000);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    c.start(&mut pmu_route, &h).unwrap();
    let mut bad = cfg;
    bad.timeouts.seconds = u32::MAX;
    let n = h.records().len();
    assert_eq!(
        c.configure(&mut pmu_route, &h, bad),
        Err(Error::Invalid(Invalid::Timing))
    );
    bad = cfg;
    bad.timeouts.warning_percent = 100;
    assert_eq!(
        c.configure(&mut pmu_route, &h, bad),
        Err(Error::Invalid(Invalid::Ratio))
    );
    bad.cluster = One;
    assert_eq!(
        c.configure(&mut pmu_route, &h, bad),
        Err(Error::Invalid(Invalid::Cluster))
    );
    assert_eq!(h.records().len(), n);
    assert_eq!(c.config(), cfg);
    assert_eq!(c.state(), State::Armed);
}
#[test]
fn incomplete_programming() {
    let pm = pmu();
    let mut pmu_route = router(&pm);
    let h = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config::zuma(24_000_000);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), Some(m.window(STRIDE)), cfg).unwrap();
    pm.with_device(|d, _| d.inject(-2));
    assert_eq!(
        c.start(&mut pmu_route, &h),
        Err(Error::Device(Fault::Pmu(hw::Kind::Device)))
    );
    assert_eq!(c.state(), State::Changing);
    c.stop(&mut pmu_route, &h).unwrap();
    h.with_device(|d, _| d.inject(Some(Injection::Lock(STRIDE + S3C2410_WTDAT.offset))));
    assert_eq!(
        c.start(&mut pmu_route, &h),
        Err(Error::Device(Fault::Readback(S3C2410_WTDAT.offset)))
    );
    assert!(c.snapshot(Zero).unwrap().running());
    pm.with_device(|d, _| d.inject(-2));
    assert!(c.stop(&mut pmu_route, &h).is_err());
    assert_eq!(c.state(), State::Changing);
    c.stop(&mut pmu_route, &h).unwrap();
    h.with_device(|d, _| d.inject(None));
    c.start(&mut pmu_route, &h).unwrap();
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.stop(&mut pmu_route, &h), Err(Error::Gone));
}
#[test]
fn limits() {
    assert!(Counter::new(0, 1).is_err());
    assert!(Counter::new(1, 0).is_err());
    assert!(Counter::new(u32::MAX, u32::MAX).is_err());
    assert!(Counter::new(128, 1).unwrap().warning(99).is_err());
    let last = Counter::new(128, 256 * 65535).unwrap();
    assert_eq!(last.count(), u16::MAX);
    assert_eq!(last.divisor(), 32768);
    assert!(Counter::new(128, 256 * 65535 + 1).is_err());
}
proptest! {
#[test]
fn rounded_up(hz in 1..=96_000_000u32,sec in 1..600u32,pct in 1..100u8){
if let Ok(c)=Counter::new(hz,sec){
let cycles=u64::from(c.count())*u64::from(c.divisor());
let requested=u64::from(hz.div_ceil(128))*128*u64::from(sec);
prop_assert!(cycles>=requested);
prop_assert!(cycles-requested<u64::from(c.divisor()));
prop_assert!(c.duration(hz).unwrap()>=s(u64::from(sec)));
if let Ok(early)=c.warning(pct){
prop_assert_eq!(u32::from(early.count()),u32::from(c.count())*u32::from(pct)/100);
prop_assert_eq!(early.divisor(),c.divisor());
}
}
}
}
