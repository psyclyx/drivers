//! Sink sharing with the real LPG provider and both power paths.
use proptest::prelude::*;
use pwm::{Pattern, Pulse, Signal};
use qcom_lpg::regs::REG_ENABLE_CONTROL;
use qcom_lpg_model::{CONFIG as BANK, PAGES, WAVE, bus, sample};
use qcom_tri_led::{
    Controller, Error, Fault, Invalid, Mode, Setting, State, Unsupported,
    regs::{PBS_TRIG_SET, TRILED_REG_EN_CTL, TRILED_SUBTYPE_LED2H0L12},
    wire,
};
use qcom_tri_led_model::{CONFIG, DUAL, LED, Model, ModelConfig, PBS, attach};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, TargetBus};
type Bank = qcom_lpg::Controller<3>;
fn rig(dual: bool) -> (Sim<FlatRegs>, TargetBus, Bank, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    attach(&mut b, dual);
    let mut bank = Bank::new(BANK).unwrap();
    let mut c = Controller::new(if dual { DUAL } else { CONFIG }).unwrap();
    s.run(bank.start(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    (s, b, bank, c)
}
fn led(b: &mut TargetBus) -> &mut Model {
    b.target(LED).unwrap()
}
fn pbs(b: &mut TargetBus) -> &mut Model {
    b.target(PBS).unwrap()
}
fn pattern() -> Pattern<'static> {
    let Signal::Modulated { pattern, .. } = WAVE else {
        unreachable!()
    };
    pattern
}
#[test]
fn map_and_level() {
    let (s, mut b, mut bank, mut c) = rig(false);
    s.run(c.set(&mut b, &mut bank, &s, 0, Mode::Brightness(170)))
        .unwrap();
    assert_eq!(led(&mut b).reg(TRILED_REG_EN_CTL), 0x92);
    assert!(bank.output(0).is_none());
    let pulse = bank.output(1).unwrap();
    assert_eq!(pulse.duty, (1 << pulse.clock.bits()) * 2 / 3);
    b.log.clear();
    s.run(c.set(&mut b, &mut bank, &s, 0, Mode::Brightness(170)))
        .unwrap();
    assert_eq!(b.log, [] as [_; 0]);
    s.run(c.set(
        &mut b,
        &mut bank,
        &s,
        0,
        Mode::Blink {
            on_ms: 50,
            off_ms: 100,
        },
    ))
    .unwrap();
    assert_eq!(
        c.outputs()[0],
        Setting::Blink(Pulse {
            period_ns: 150_000_000,
            duty_ns: 50_000_000
        })
    );
    s.run(c.set(
        &mut b,
        &mut bank,
        &s,
        0,
        Mode::Blink {
            on_ms: 20,
            off_ms: 0,
        },
    ))
    .unwrap();
    assert_eq!(c.outputs()[0], Setting::Level(255));
    s.run(c.set(
        &mut b,
        &mut bank,
        &s,
        0,
        Mode::Blink {
            on_ms: 0,
            off_ms: 1,
        },
    ))
    .unwrap();
    assert_eq!(led(&mut b).enabled(), 0);
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn synchronized_pattern_replacement() {
    let (s, mut b, mut bank, mut c) = rig(false);
    for levels in [&[0, 40, 100][..], &[20, 0, 40][..]] {
        let mode = Some(Mode::Breath(Pattern {
            percent: levels,
            ..pattern()
        }));
        s.run(c.apply(
            &mut b,
            &mut bank,
            &s,
            [mode, mode, Some(Mode::Brightness(250))],
        ))
        .unwrap();
        assert_eq!(led(&mut b).enabled(), 7);
        for t in [0, 60, 120, 180, 240, 300] {
            assert_eq!(sample(&mut b, BANK, 0, t), sample(&mut b, BANK, 1, t));
        }
        let (clock, v) = sample(&mut b, BANK, 1, 0).unwrap();
        assert_eq!(v, clock.entry(levels[0]).unwrap());
    }
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    assert_eq!(bank.state(), qcom_lpg::State::Idle);
    assert_eq!(led(&mut b).reg(TRILED_REG_EN_CTL), 0x12);
}
#[test]
fn one_boost_vote_for_both_sinks() {
    let (s, mut b, mut bank, mut c) = rig(true);
    for index in [1, 0] {
        s.run(c.set(&mut b, &mut bank, &s, index, Mode::Brightness(80)))
            .unwrap();
        assert_eq!(pbs(&mut b).requests, [true]);
    }
    s.run(c.set(&mut b, &mut bank, &s, 1, Mode::Brightness(0)))
        .unwrap();
    assert_eq!(pbs(&mut b).requests, [true]);
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    assert_eq!(pbs(&mut b).requests, [true, false]);
}
#[test]
fn retry_after_power_error() {
    let (s, mut b, mut bank, mut c) = rig(true);
    pbs(&mut b).inject(Injection::Write(PBS_TRIG_SET, hw::Kind::Device));
    assert_eq!(
        s.run(c.set(&mut b, &mut bank, &s, 0, Mode::Brightness(80))),
        Err(Fault::Bus(hw::Kind::Device).into())
    );
    assert_eq!(c.state(), State::Changing);
    assert_eq!(led(&mut b).enabled(), 0);
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    assert_eq!(pbs(&mut b).requests, [false]);
    assert_eq!(bank.output(1), None);
}

#[test]
fn provider_failure_can_gate_sinks() {
    let (s, mut b, mut bank, mut c) = rig(false);
    s.run(c.set(&mut b, &mut bank, &s, 1, Mode::Brightness(140)))
        .unwrap();
    b.target::<qcom_lpg_model::Model>(PAGES[1])
        .unwrap()
        .inject(Injection::Ignore(REG_ENABLE_CONTROL));
    assert_eq!(
        s.run(c.set(&mut b, &mut bank, &s, 0, Mode::Brightness(255))),
        Err(Fault::Provider(hw::Kind::Device).into())
    );
    assert_eq!(led(&mut b).enabled(), 2);
    s.run(c.quiesce(&mut b, &s)).unwrap();
    assert_eq!(led(&mut b).enabled(), 0);
    s.run(bank.stop(&mut b, &s)).unwrap();
    s.run(bank.start(&mut b, &s)).unwrap();
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn neighbors_and_bad_settings() {
    let (s, mut b, mut bank, mut c) = rig(true);
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    b.attach(
        LED,
        Model::new(ModelConfig::Led {
            subtype: TRILED_SUBTYPE_LED2H0L12,
            control: 0x31,
        }),
    );
    s.run(c.start(&mut b, &s)).unwrap();
    b.log.clear();
    assert_eq!(
        s.run(c.apply(
            &mut b,
            &mut bank,
            &s,
            [Some(Mode::Brightness(50)), None, Some(Mode::Brightness(80))]
        )),
        Err(Invalid::Source(2).into())
    );
    assert_eq!(b.log, [] as [_; 0]);
    s.run(c.set(&mut b, &mut bank, &s, 0, Mode::Brightness(254)))
        .unwrap();
    assert_eq!(led(&mut b).enabled(), 5);
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    assert_eq!(pbs(&mut b).requests, [] as [bool; 0]);
    assert_eq!(led(&mut b).enabled(), 4);
    attach(&mut b, false);
    assert_eq!(s.run(c.start(&mut b, &s)), Err(Unsupported::Pbs.into()));
    led(&mut b).vanish();
    assert_eq!(s.run(c.start(&mut b, &s)), Err(Error::Gone));
    let mut cfg = CONFIG;
    cfg.sources[0] = cfg.sources[1];
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Config))
    ));
}
proptest! {
#[test]
fn blink(on_ms in 1..=u32::MAX,off_ms in 1..=u32::MAX){
let (setting,signal)=wire::prepare(1_000_000,Setting::Off,Mode::Blink{on_ms,off_ms}).unwrap();
prop_assert!(signal.valid());
let expected=Pulse{period_ns:(u64::from(on_ms)+u64::from(off_ms))*1_000_000,duty_ns:u64::from(on_ms)*1_000_000};
prop_assert_eq!(setting,Setting::Blink(expected));
prop_assert_eq!(signal,Signal::Fixed(expected));
}
#[test]
fn level_and_enable(level in any::<u8>(),period in 255..=u64::MAX,mask in any::<u8>()){
let (setting,signal)=wire::prepare(period,Setting::Off,Mode::Brightness(level)).unwrap();
prop_assert_eq!(setting.brightness(),level);
match signal{
Signal::Off=>prop_assert_eq!(level,0),
Signal::Fixed(bank)=>prop_assert_eq!(u128::from(bank.duty_ns),u128::from(period)*u128::from(level)/255),
Signal::Modulated{..}=>unreachable!(),
}
for i in 0..3{
prop_assert_eq!(wire::mask(mask)&wire::bit(i).unwrap()!=0,mask&(1<<i)!=0);
}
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
    let mut bank = Bank::new(BANK).unwrap();
    {
        let f = c.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.set(&mut b, &mut bank, &h, 0, Mode::Brightness(150));
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    {
        let f = c.apply(&mut b, &mut bank, &h, [Some(Mode::Breath(pattern())); 3]);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &mut bank, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
