//! Divider search against a direct model, output updates and LUT sharing.
use proptest::prelude::*;
use pwm::{Pattern, Pulse, Signal};
use qcom_lpg::{
    Clock, Controller, Error, Fault, Invalid, Ramp, State, Unsupported,
    regs::{
        EN_OUT_BIT, PWM_SIZE_PWM_MASK, REG_ENABLE_CONTROL, REG_LUT_1_LSB, REG_LUT_RAMP_CONTROL,
        REG_PWM_SIZE_CLK, SUBTYPE_PWM,
    },
};
use qcom_lpg_model::{CONFIG, Model, ModelConfig, PAGES, WAVE, bus, sample};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, TargetBus};
const PERIOD: u64 = 1_500_000;
fn fixed(percent: u32) -> Signal<'static> {
    Signal::Fixed(Pulse::ratio(PERIOD, percent, 100).unwrap())
}
fn ramp(percent: &[u8]) -> Signal<'_> {
    Signal::Modulated {
        period_ns: PERIOD,
        pattern: Pattern {
            percent,
            step_ms: 5,
            pause_low: 0,
            pause_high: 2,
            descending: true,
            repeat: false,
            alternate: false,
        },
    }
}
fn rig() -> (Sim<FlatRegs>, TargetBus, Controller<3>) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    (h, b, c)
}
fn page(b: &mut TargetBus, index: usize) -> &mut Model {
    b.target::<Model>(PAGES[index]).unwrap()
}
#[test]
fn latch_preserves_live_enable() {
    let (s, mut b, mut c) = rig();
    s.run(c.apply(&mut b, &s, 0, fixed(20))).unwrap();
    let out = c.output(0).unwrap();
    assert_eq!(out.duty, (1 << out.clock.bits()) / 5);
    assert_eq!(sample(&mut b, CONFIG, 0, 0), Some((out.clock, out.duty)));
    assert_eq!(page(&mut b, 0).syncs, 1);
    b.log.clear();
    s.run(c.apply(&mut b, &s, 0, fixed(100))).unwrap();
    assert_eq!(
        sample(&mut b, CONFIG, 0, 0).unwrap().1,
        (1 << out.clock.bits()) - 1
    );
    assert_eq!(page(&mut b, 0).syncs, 2);
    assert!(b.log.iter().all(|e| e.1 != REG_ENABLE_CONTROL));
    s.run(c.apply(&mut b, &s, 0, Signal::Off)).unwrap();
    assert!(sample(&mut b, CONFIG, 0, 0).is_none());
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn shared_table_and_group_restart() {
    let (s, mut b, mut c) = rig();
    s.run(c.apply(&mut b, &s, 0, WAVE)).unwrap();
    let ticks = 1u16 << c.output(0).unwrap().clock.bits();
    for (i, percent) in [0, 0, 25, 50, 75, 100, 75, 50, 25, 0]
        .into_iter()
        .enumerate()
    {
        assert_eq!(
            sample(&mut b, CONFIG, 0, 60 * i as u64).unwrap().1,
            (ticks * percent / 100).min(ticks - 1)
        );
    }
    assert_eq!(page(&mut b, 3).reg(REG_LUT_1_LSB + 1) & 0x80, 0x80);
    b.log.clear();
    s.run(c.apply(&mut b, &s, 1, WAVE)).unwrap();
    assert!(
        b.log
            .iter()
            .all(|e| e.0 != PAGES[3] || e.1 == REG_LUT_RAMP_CONTROL)
    );
    assert_eq!(page(&mut b, 3).triggers, [1, 3]);
    b.log.clear();
    assert_eq!(
        s.run(c.apply(&mut b, &s, 0, ramp(&[0, 22, 50]))),
        Err(Invalid::Conflict(1).into())
    );
    assert_eq!(
        s.run(c.apply(&mut b, &s, 2, ramp(&[100; 36]))),
        Err(Invalid::Space.into())
    );
    assert_eq!(b.log, [] as [_; 0]);
    s.run(c.apply(&mut b, &s, 2, ramp(&[0, 50, 100]))).unwrap();
    assert_eq!(page(&mut b, 3).triggers, [1, 3, 4]);
    for (ms, level) in [
        (0, ticks - 1),
        (14, ticks - 1),
        (15, ticks / 2),
        (20, 0),
        (2000, 0),
    ] {
        assert_eq!(sample(&mut b, CONFIG, 2, ms).unwrap().1, level);
    }
    s.run(c.apply(&mut b, &s, 0, Signal::Off)).unwrap();
    s.run(c.apply(&mut b, &s, 1, ramp(&[0, 22, 50]))).unwrap();
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn pwm_only_handoff() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    b.attach(
        PAGES[1],
        Model::new(ModelConfig::Channel {
            subtype: SUBTYPE_PWM,
            enable: EN_OUT_BIT | 1,
        }),
    );
    let mut c = Controller::new(CONFIG).unwrap();
    assert_eq!(h.run(c.start(&mut b, &h)).unwrap().enabled, 2);
    assert_eq!(page(&mut b, 1).reg(REG_ENABLE_CONTROL), 1);
    assert_eq!(c.check(1, WAVE), Err(Unsupported::Pattern.into()));
    h.run(c.apply(
        &mut b,
        &h,
        1,
        Signal::Fixed(Pulse {
            period_ns: 1_000_000_000,
            duty_ns: 125_000_000,
        }),
    ))
    .unwrap();
    assert_eq!(
        page(&mut b, 1).reg(REG_PWM_SIZE_CLK),
        0x80 | PWM_SIZE_PWM_MASK | 2
    );
    assert_eq!(sample(&mut b, CONFIG, 1, 0).unwrap().1, 64);
}
#[test]
fn failed_pattern_recovery() {
    let (s, mut b, mut c) = rig();
    page(&mut b, 3).inject(Injection::Ignore(REG_LUT_1_LSB + 2));
    assert_eq!(
        s.run(c.apply(&mut b, &s, 0, WAVE)),
        Err(Fault::Readback(REG_LUT_1_LSB + 2).into())
    );
    assert_eq!(c.state(), State::Changing);
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.apply(&mut b, &s, 1, WAVE)).unwrap();
    page(&mut b, 1).vanish();
    assert_eq!(s.run(c.stop(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn rejects_invalid_config_and_signals() {
    let mut cfg = CONFIG;
    cfg.lut = Some(qcom_lpg::Memory::Lut(PAGES[1]));
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Config))
    ));
    cfg = CONFIG;
    cfg.pages[0] = cfg.pages[1];
    assert!(Controller::new(cfg).is_err());
    let (_, _, c) = rig();
    assert_eq!(c.check(3, WAVE), Err(Invalid::Channel(3).into()));
    assert_eq!(c.check(0, ramp(&[])), Err(Invalid::Signal.into()));
    assert_eq!(c.check(0, ramp(&[101])), Err(Invalid::Signal.into()));
    assert_eq!(
        c.check(
            0,
            Signal::Fixed(Pulse {
                period_ns: 7,
                duty_ns: 8
            })
        ),
        Err(Invalid::Signal.into())
    );
    assert_eq!(Clock::nearest(0), Err(Invalid::Signal.into()));
}

proptest! {
#[test]
fn closest_period(ns in 1..=400_000_000_000u64,kind in any::<u8>(),level in 0..=100u8){
// Subtype 12 has its own clocks, see closest_clock in sm8850.rs.
prop_assume!(kind!=12);
let clock=Clock::nearest(ns).unwrap();
let mut best=(u64::MAX,9u8);
for size in [6u8,9]{
for hz in [1024u64,32_768,19_200_000]{
for div in [1u64,3,5,6]{
for power in 0..=7{
let cycles=(div<<power)<<size;
let period=(cycles*2_000_000_000+hz)/(hz*2);
best=best.min((period.abs_diff(ns),9-size));
}
}
}
}
prop_assert_eq!(best,(clock.period_ns().abs_diff(ns),9-clock.bits()));
let [sel,divider]=clock.encode(kind);
prop_assert_eq!(Clock::decode(kind,sel,divider),Some(clock));
let pulse=Pulse{period_ns:100,duty_ns:u64::from(level)};
prop_assert_eq!(clock.entry(level),clock.duty(pulse));
}
#[test]
fn lut_bounds(index in any::<u8>(),len in 0..65usize){
let data=vec![100;len];
let Signal::Modulated{pattern,..}=ramp(&data) else{unreachable!()};
let result=Ramp::new(index,pattern);
prop_assert_eq!(result.is_ok(),len>0&&usize::from(index)+len<=47);
}
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let mut c = Controller::new(CONFIG).unwrap();
    {
        let f = c.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.apply(&mut b, &h, 0, WAVE);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
