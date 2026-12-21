//! Sampling timer, filter, threshold and IRQ behavior.
use hw::{Mmio, time::ms};
use proptest::prelude::*;
use qcom_bwmon::{
    Config, Controller, Error, Fault, Invalid, State, Zones,
    regs::{GLB_INT_CLR, GLB_INT_EN, MON_INT_CLR, MON_INT_EN, MON2_CLEAR, MON2_EN},
    window::{highest, peak},
};
use qcom_bwmon_model::{CONFIG, Injection, LOCAL, Model, ZONES};
use sim::{DMA_BASE, Sim};
fn window(s: &Sim<Model>, id: u32, units: u32) {
    s.with_device(|d, _| d.traffic(id, u64::from(CONFIG.unit) * u64::from(units)));
    s.advance(ms(4));
}
#[test]
fn window_math() {
    let p = CONFIG.plan(ZONES).unwrap();
    assert_eq!(
        (p.low, p.medium, p.high, p.ticks, p.counts),
        (0, 16, 64, 76_800, 0x01ff_03ff)
    );
    let rounded = CONFIG
        .plan(Zones {
            up: ZONES.up + 1,
            ..ZONES
        })
        .unwrap();
    assert_eq!(rounded.high, 65);
    for bad in [
        Zones {
            up: u64::MAX,
            ..ZONES
        },
        Zones {
            window_ms: 0,
            ..ZONES
        },
        Zones {
            window_ms: 900,
            ..ZONES
        },
        Zones {
            down: ZONES.up + 1,
            ..ZONES
        },
        Zones { up: 0, ..ZONES },
    ] {
        assert!(CONFIG.plan(bad).is_err());
    }
    for cfg in [
        Config { unit: 9, ..CONFIG },
        Config { port: 32, ..CONFIG },
        Config {
            timer_hz: 0,
            ..CONFIG
        },
        Config {
            throttle: 32,
            ..CONFIG
        },
    ] {
        assert_eq!(cfg.plan(ZONES), Err(Error::Invalid(Invalid::Config)));
    }
}
#[test]
fn mixed_zones_and_rearm() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(m.window(LOCAL), m.window(0), CONFIG);
    let irq = c.irq_handle();
    c.start(&s, ZONES).unwrap();
    assert!(irq.take_irq().unwrap().is_none());
    for _ in 0..2 {
        window(&s, 0, 12);
    }
    window(&s, 0, 32);
    for _ in 0..2 {
        window(&s, 0, 10);
    }
    assert!(!s.irq_asserted());
    window(&s, 0, 11);
    assert!(s.irq_asserted());
    let i = irq.take_irq().unwrap().unwrap();
    assert_eq!(i.events(), 2);
    assert!(irq.take_irq().unwrap().is_none());
    window(&s, 0, 72);
    let sample = c.on_irq(&s, i).unwrap();
    assert_eq!(
        (sample.events, sample.zone, sample.counts),
        (10, 3, [0, 0, 0, 1])
    );
    assert_eq!(sample.peak_bytes_per_second, 72 * 65_536 * 250);
    assert!(!s.irq_asserted());
    window(&s, 0, 79);
    assert!(s.irq_asserted());
}
#[test]
fn global_ownership_and_clear_order() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    m.write(GLB_INT_EN, 0x21);
    m.window(LOCAL).write(MON_INT_EN, 3);
    let mut c = Controller::new(m.window(LOCAL), m.window(0), CONFIG);
    c.start(&s, ZONES).unwrap();
    assert_eq!(m.read(GLB_INT_EN), 0x29);
    assert_eq!(m.window(LOCAL).read(MON_INT_EN), 0xf3);
    window(&s, 0, 80);
    c.stop(&s).unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(m.read(GLB_INT_EN), 0x21);
    assert_eq!(m.window(LOCAL).read(MON_INT_EN), 3);
    s.with_device(|d, _| {
        assert!(d.writes.ends_with(&[
            (LOCAL + MON2_CLEAR.offset, 2),
            (LOCAL + MON_INT_CLR.offset, 0xf0),
            (GLB_INT_CLR.offset, 8)
        ]));
    });
}
#[test]
fn filtered_poll_and_suspend() {
    let cfg = Config {
        mask: 0xff,
        matching: 3,
        ..CONFIG
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(m.window(LOCAL), m.window(0), cfg);
    c.start(&s, ZONES).unwrap();
    c.throttle(&s, 7).unwrap();
    assert_eq!(c.throttle(&s, 32), Err(Error::Invalid(Invalid::Config)));
    assert_eq!(m.window(LOCAL).read(MON2_EN), 0x0007_0001);
    window(&s, 1, 81);
    assert_eq!(c.poll(&s).unwrap().peak_bytes, 0);
    window(&s, 3, 23);
    window(&s, 3, 34);
    window(&s, 3, 21);
    let sample = c.poll(&s).unwrap();
    assert_eq!(
        (sample.events, sample.zone, sample.peak_bytes),
        (0, 2, 34 * 65_536)
    );
    c.suspend(&s).unwrap();
    s.with_device(|d, _| d.inject(Injection::Reset));
    window(&s, 3, 100);
    assert_eq!(c.poll(&s), Err(Error::Invalid(Invalid::State)));
    c.resume(&s).unwrap();
    window(&s, 3, 80);
    assert!(s.irq_asserted());
    c.configure(
        &s,
        Zones {
            up: 2 * ZONES.up,
            ..ZONES
        },
    )
    .unwrap();
    window(&s, 3, 80);
    assert!(!s.irq_asserted());
}
#[test]
fn rejected_enable_recovery() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(m.window(LOCAL), m.window(0), CONFIG);
    s.with_device(|d, _| d.inject(Injection::Lock(true)));
    assert_eq!(c.start(&s, ZONES), Err(Error::Device(Fault::Readback(0))));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|d, _| d.inject(Injection::Lock(false)));
    c.stop(&s).unwrap();
    c.start(&s, ZONES).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
}
proptest! {
 #[test]
 fn zone_precedence(events:u8,counts:u32){
   let triggered=(0..4).rev().find(|n|events&(1<<n)!=0);
   let populated=(0..4).rev().find(|n|counts>>(n*8)&255!=0);
   prop_assert_eq!(highest(events,counts),triggered.or(populated).unwrap_or(0));
 }
 #[test]
 fn conversion(n in 0..65536u32){
   let bytes=peak(n,CONFIG.unit);
   prop_assert_eq!(bytes,if n==0{0}else{u64::from(n+1)*65536});
 }
}
