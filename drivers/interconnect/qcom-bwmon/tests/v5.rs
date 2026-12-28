//! Version 5 monitor: own interrupt, clear registers without self-clearing.
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_bwmon::{
    Config, Controller, Error, Governor, Invalid, State, Tuning, Zones,
    regs::{
        MON3_CLEAR, MON3_EN, MON3_INT_CLR, MON3_INT_EN, MON3_INT_STATUS, MON3_SW,
        MON3_ZONE_ACTIONS, MON3_ZONE_CNT_THRES, MONITOR_V5, ZONE_ACTIONS,
    },
};
use qcom_bwmon_model::{CONFIG_V5, Injection, Model, ZONES};
use sim::{DMA_BASE, Sim};

fn world() -> Sim<Model> {
    Sim::new(Model::v5(CONFIG_V5), DMA_BASE)
}
fn window(s: &Sim<Model>, units: u64) {
    s.with_device(|d, _| d.traffic(0, u64::from(CONFIG_V5.unit) * units));
    s.advance(ms(4));
}
#[test]
fn sample_and_clear() {
    let s = world();
    let io = s.mmio();
    let mut c = Controller::v5(s.mmio(), CONFIG_V5);
    c.start(&s, ZONES).unwrap();
    assert_eq!(io.read(MON3_SW), 76_800);
    assert_eq!(io.read(MON3_ZONE_ACTIONS), ZONE_ACTIONS);
    assert_eq!(io.read(MON3_ZONE_CNT_THRES), 0x01ff_03ff);
    assert_eq!((io.read(MON3_EN), io.read(MON3_INT_EN)), (1, 15));
    assert_eq!((io.read(MON3_CLEAR), io.read(MON3_INT_CLR)), (0, 0));
    window(&s, 72);
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(irq.events(), 8);
    assert!(!s.irq_asserted());
    let sample = c.on_irq(&s, irq).unwrap();
    assert_eq!((sample.zone, sample.peak_bytes), (3, 72 * 65_536));
    // A clear left in place would hold these counters at zero.
    window(&s, 32);
    let sample = c.poll(&s).unwrap();
    assert_eq!((sample.zone, sample.peak_bytes), (2, 32 * 65_536));
    window(&s, 80);
    assert!(s.irq_asserted());
    c.stop(&s).unwrap();
    assert_eq!((io.read(MON3_INT_STATUS), io.read(MON3_EN)), (0, 0));
    s.with_device(|d, _| {
        assert!(d.writes.ends_with(&[
            (MON3_CLEAR.offset, 2),
            (MON3_CLEAR.offset, 0),
            (MON3_INT_CLR.offset, 15),
            (MON3_INT_CLR.offset, 0),
        ]));
    });
}
#[test]
fn narrower_fields() {
    let s = world();
    // 60 ms are 1152000 ticks, more than the 20 bits of version 5.
    let long = Zones {
        window_ms: 60,
        ..ZONES
    };
    assert!(CONFIG_V5.plan(long).is_ok());
    let mut c = Controller::v5(s.mmio(), CONFIG_V5);
    assert_eq!(c.start(&s, long), Err(Invalid::Window.into()));
    for bad in [
        Config {
            throttle: 1,
            ..CONFIG_V5
        },
        Config {
            port: 1,
            ..CONFIG_V5
        },
    ] {
        let mut c = Controller::v5(s.mmio(), bad);
        assert_eq!(c.start(&s, ZONES), Err(Invalid::Config.into()));
        assert_eq!(c.state(), State::Attached);
    }
    s.with_device(|d, _| assert_eq!(d.writes.len(), 0));
    c.start(&s, ZONES).unwrap();
    assert_eq!(c.throttle(&s, 0), Err(Invalid::Config.into()));
    assert_eq!(c.configure(&s, long), Err(Invalid::Window.into()));
    assert_eq!(c.state(), State::Running);
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = world();
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let tuning = Tuning {
            sample_ms: 4,
            ..Tuning::LINUX
        };
        let mut g = Governor::new(tuning, 800)?;
        let mut c = Controller::v5(m.window(0), CONFIG_V5);
        let irq = c.irq_handle();
        c.start(&s, g.zones(CONFIG_V5)?)?;
        window(&s, 128);
        let latched = irq.take_irq()?.unwrap();
        let decision = c.regulate(&s, &mut g, Some(&latched))?;
        assert_eq!(decision.measured, 2000);
        c.suspend(&s)?;
        s.with_device(|d, _| d.inject(Injection::Reset));
        c.resume(&s)?;
        c.poll(&s)?;
        c.stop(&s)
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MONITOR_V5).count(), 0);
    assert_eq!(audit::sync(&trace, MONITOR_V5).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 50);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
