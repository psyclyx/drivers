//! Pulse sequencing, battery and thermal arbitration, and recovery.
use hw::{Kind, time::us};
use proptest::prelude::*;
use qcom_flash::{
    Battery, Budget, Config, Controller, Current, Error, Fault, Input, Invalid, Mode, Plan, Power,
    Profile, Request, Resolution, State, Strobe, Thermal, Unsupported, Wait,
    power::MAX_TOTAL_UA,
    profile::TRIPS,
    regs::{
        ALL_RAMP_UP_DONE, EN_LED_CTRL, REG_LED_STATUS2, REG_LED1N2_ICLAMP_LOW, REG_LED3_ICLAMP_LOW,
        REG_LPG_INPUT_CTRL, REG_MITIGATION_SW, REG_MOD_CTRL, REG_MULTI_STROBE_CTRL,
        REG_RGLR_RAMP_RATE, REG_SAFETY_TMR, REG_STROBE_CTRL, REG_THERMAL_RMP_DN_RATE,
        REG_THERMAL_THRSH1, REG_VPH_DROOP_THRESHOLD, VPH_DROOP_FAULT_MASK,
    },
};
use qcom_flash_model::{CONFIG, Injection, Model, ModelConfig, PAGE, PULSE};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection as Access, TargetBus};
const SUPPLY: Input = Input::Limit(2_000_000);
const TORCH: Request = Request {
    ua: 175_000,
    mode: Mode::Torch,
};
fn setup(cfg: Config, dev: ModelConfig) -> (Sim<FlatRegs>, TargetBus, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = TargetBus::default().with(PAGE, Model::new(dev));
    let mut c = Controller::new(cfg).unwrap();
    assert_eq!(s.run(c.start(&mut b, &s)).unwrap().subtype, dev.subtype);
    (s, b, c)
}
fn model(b: &mut TargetBus) -> &mut Model {
    b.target(PAGE).unwrap()
}
#[test]
fn independent_timers() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    let plan = s.run(c.apply(&mut b, &s, PULSE, SUPPLY)).unwrap();
    assert_eq!(plan.total(), 750_000);
    assert_eq!(model(&mut b).reg(REG_SAFETY_TMR), 0x87);
    assert!(s.run(c.wait_ramp(&mut b, &s, true)).unwrap().up());
    model(&mut b).elapse(40);
    let mut pair = PULSE;
    pair[1] = Some(TORCH);
    s.run(c.apply(&mut b, &s, pair, SUPPLY)).unwrap();
    assert_eq!(model(&mut b).currents(), [750_000, 175_000, 0]);
    model(&mut b).elapse(39);
    s.run(c.apply(&mut b, &s, pair, SUPPLY)).unwrap();
    assert_eq!(model(&mut b).active(), 3);
    model(&mut b).elapse(1);
    assert_eq!(s.run(c.on_irq(&mut b, &s, 0)).unwrap().expired, 1);
    assert_eq!(model(&mut b).currents(), [0, 175_000, 0]);
    assert_eq!(c.plan().enabled(), 2);
    s.run(c.off(&mut b, &s, 2)).unwrap();
    assert!(s.run(c.wait_ramp(&mut b, &s, false)).unwrap().down());
    assert_eq!(model(&mut b).reg(REG_MOD_CTRL), 0);
    assert_eq!(model(&mut b).unsafe_changes, 0);
}
#[test]
fn simulated_strobes() {
    let mut cfg = CONFIG;
    cfg.channels[1].as_mut().unwrap().strobe = Strobe::Pin {
        edge: true,
        active_high: false,
    };
    cfg.channels[2].as_mut().unwrap().strobe = Strobe::Lpg;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Pair))
    ));
    cfg.profile.route = 2;
    let (s, mut b, mut c) = setup(cfg, ModelConfig::default());
    assert_eq!(model(&mut b).reg(REG_MULTI_STROBE_CTRL), 0x80);
    assert_eq!(model(&mut b).reg(REG_LPG_INPUT_CTRL), 1);
    let pair = Request {
        ua: 1_000_000,
        mode: Mode::Flash(10),
    }
    .split(6)
    .unwrap();
    let mut conflict = pair;
    conflict[0] = Some(TORCH);
    b.log.clear();
    assert_eq!(
        s.run(c.apply(&mut b, &s, conflict, SUPPLY)),
        Err(Invalid::Pair.into())
    );
    assert_eq!(
        b.log,
        [] as [(spmi::Peripheral, u8, bool, std::vec::Vec<u8>); 0]
    );
    s.run(c.apply(&mut b, &s, pair, SUPPLY)).unwrap();
    assert_eq!(model(&mut b).active(), 0);
    assert_eq!(
        [0, 1, 2].map(|i| model(&mut b).reg(REG_STROBE_CTRL + i)),
        [5, 6, 5]
    );
    model(&mut b).trigger(6);
    assert_eq!(model(&mut b).currents(), [0, 500_000, 500_000]);
    model(&mut b).elapse(10);
    assert_eq!(s.run(c.on_irq(&mut b, &s, 0)).unwrap().expired, 6);
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn budget_and_thermal_probe() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    let boot = model(&mut b).config().thresholds;
    for (t, limit) in [
        (66, MAX_TOTAL_UA),
        (67, 1_000_000),
        (92, 500_000),
        (107, 200_000),
        (152, 200_000),
    ] {
        model(&mut b).inject(Injection::Temperature(t));
        assert_eq!(
            s.run(c.available(&mut b, &s, PULSE, SUPPLY)),
            Ok(Budget {
                input_ua: 2_000_000,
                thermal_ua: limit,
                mitigate: false
            })
        );
        assert_eq!(
            [0, 1, 2].map(|i| model(&mut b).reg(REG_THERMAL_THRSH1 + i)),
            boot
        );
    }
    assert_eq!(
        s.run(c.apply(&mut b, &s, PULSE, SUPPLY)),
        Err(Invalid::Budget(200_000).into())
    );
    assert_eq!(model(&mut b).reg(EN_LED_CTRL), 0);
    model(&mut b).inject(Injection::Bus(Access::Read(REG_LED_STATUS2, Kind::Device)));
    assert_eq!(
        s.run(c.available(&mut b, &s, PULSE, SUPPLY)),
        Err(Fault::Bus(Kind::Device).into())
    );
    assert_eq!(
        [0, 1, 2].map(|i| model(&mut b).reg(REG_THERMAL_THRSH1 + i)),
        boot
    );
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn power_estimates() {
    let power = Power::LINUX;
    let cell = Battery {
        ocv_uv: 4_000_000,
        resistance_uohm: 100_000,
        load_ua: 600_000,
    };
    let estimate = |cell| {
        power
            .budget(Input::Gauge(cell), Plan::OFF)
            .unwrap()
            .input_ua
    };
    // OCP-limited at 4.5 A and 3.55 V.
    assert_eq!(estimate(cell), 3_236_493);
    assert_eq!(
        estimate(Battery {
            ocv_uv: 3_050_000,
            ..cell
        }),
        0
    );
    assert_eq!(
        estimate(Battery {
            load_ua: 5_000_000,
            ..cell
        }),
        0
    );
    assert_eq!(
        power.budget(
            Input::Gauge(Battery {
                resistance_uohm: 0,
                ..cell
            }),
            Plan::OFF
        ),
        Err(Invalid::Battery.into())
    );
    // Voltage sag limited at 2 A and 3.05 V.
    assert_eq!(
        estimate(Battery {
            ocv_uv: 3_450_000,
            resistance_uohm: 200_000,
            ..cell
        }),
        998_181
    );
}

#[test]
fn load_mitigation_and_recovery() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    let gauge = Input::Gauge(Battery {
        ocv_uv: 3_650_000,
        resistance_uohm: 140_000,
        load_ua: 300_000,
    });
    let pair = Request {
        ua: 1_400_000,
        mode: Mode::Flash(50),
    }
    .split(3)
    .unwrap();
    let start = s.now();
    s.run(c.apply(&mut b, &s, pair, gauge)).unwrap();
    assert_eq!(s.now().since(start), us(500));
    assert_eq!(model(&mut b).reg(REG_MITIGATION_SW), 0x11);
    s.run(c.off(&mut b, &s, 1)).unwrap();
    assert_eq!(model(&mut b).reg(REG_MITIGATION_SW), 1);
    model(&mut b).inject(Injection::Power(VPH_DROOP_FAULT_MASK));
    assert_eq!(
        s.run(c.apply(&mut b, &s, pair, gauge)),
        Err(Fault::Power(VPH_DROOP_FAULT_MASK).into())
    );
    assert_eq!(c.state(), State::Idle);
    assert_eq!(model(&mut b).reg(REG_MITIGATION_SW), 0);
    model(&mut b).inject(Injection::Power(0));
    s.run(c.apply(&mut b, &s, PULSE, SUPPLY)).unwrap();
    model(&mut b).inject(Injection::Source(1));
    let report = s.run(c.on_irq(&mut b, &s, ALL_RAMP_UP_DONE)).unwrap();
    assert!(report.fault() && report.up());
    assert_eq!(model(&mut b).active(), 0);
}
#[test]
fn timer_bounds_and_reprogramming() {
    let (s, mut b, mut c) = setup(
        CONFIG,
        ModelConfig {
            ramp: false,
            ..ModelConfig::default()
        },
    );
    let mut plan = PULSE;
    for ms in [0, 9, 11, 501, 1281] {
        plan[0].as_mut().unwrap().mode = Mode::Flash(ms);
        assert_eq!(
            s.run(c.apply(&mut b, &s, plan, SUPPLY)),
            Err(Invalid::Duration.into())
        );
    }
    s.run(c.apply(&mut b, &s, PULSE, SUPPLY)).unwrap();
    assert!(matches!(
        s.run(c.wait_ramp(&mut b, &s, true)),
        Err(Error::Timeout {
            waiting_for: Wait::Ramp,
            ..
        })
    ));
    s.run(c.apply(&mut b, &s, [Some(TORCH), None, None], SUPPLY))
        .unwrap();
    assert_eq!(model(&mut b).unsafe_changes, 0);
    model(&mut b).inject(Injection::Bus(Access::Ignore(EN_LED_CTRL)));
    assert_eq!(
        s.run(c.off(&mut b, &s, 1)),
        Err(Fault::Readback(EN_LED_CTRL).into())
    );
    assert_eq!(c.state(), State::Changing);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(model(&mut b).active(), 0);
    model(&mut b).vanish();
    assert_eq!(s.run(c.start(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn settings_and_limits() {
    let mut cfg = CONFIG;
    cfg.profile.thermal = Thermal {
        limits_ua: [900_000, 450_000, 100_000],
        thresholds: [Some(73), Some(110), Some(149)],
        slow: Some(2),
        fast: Some(5),
        recover: true,
        hysteresis_c: Some(30),
        debounce: Some(3),
    };
    cfg.profile.clamps_ua = [Some(225_000), Some(350_000), Some(175_000), None];
    let (s, mut b, mut c) = setup(cfg, ModelConfig::default());
    assert_eq!(
        [0, 1, 2].map(|i| model(&mut b).reg(REG_THERMAL_THRSH1 + i)),
        [2, 0, 4]
    );
    assert_eq!(model(&mut b).reg(REG_THERMAL_RMP_DN_RATE), 0xa5);
    assert_eq!(model(&mut b).reg(REG_LED1N2_ICLAMP_LOW), 17);
    assert_eq!(model(&mut b).reg(REG_LED3_ICLAMP_LOW), 13);
    assert_eq!(model(&mut b).reg(REG_VPH_DROOP_THRESHOLD), 0x25);
    assert_eq!(model(&mut b).reg(REG_RGLR_RAMP_RATE), 0x55);
    s.run(c.stop(&mut b, &s)).unwrap();
    b.attach(
        PAGE,
        Model::new(ModelConfig {
            subtype: 7,
            ..ModelConfig::default()
        }),
    );
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Unsupported::Subtype(7).into())
    );
    for table in TRIPS {
        assert!(table.iter().all(|&x| x >= 67));
    }
    for code in 0..8 {
        assert_eq!(Profile::ramp(200 << code), Some(code));
    }
    cfg.profile.warmup_us = 257;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Settings))
    ));
}
proptest! {
#[test]
fn quantization(ua in 5_000..=1_600_000u32,r in any::<u8>(),ms in 1..=128u16,mask in 1..8u8){
let current=Current::select(ua,Resolution::decode(r)).unwrap();
let step=[12_500,10_000,7500,5000][current.resolution as usize];
prop_assert_eq!(current.ua(),ua/step*step);
prop_assert_eq!(Mode::Flash(ms*10).timer(),Some(0x80|((ms-1) as u8)));
let req=Request{ua:ua.max(15_000),mode:Mode::Torch};
let split=req.split(mask).unwrap();
prop_assert_eq!(split.iter().flatten().count() as u32,mask.count_ones());
prop_assert!(split.iter().flatten().map(|x|x.ua).sum::<u32>()<=req.ua);
}
#[test]
fn power_is_bounded(ocv_uv in any::<u32>(),resistance_uohm in 1..=u32::MAX,load_ua in any::<i32>(),parasitic_uohm in any::<u32>()){
let power=Power{parasitic_uohm,..Power::LINUX};
let input=Input::Gauge(Battery{ocv_uv,resistance_uohm,load_ua});
let budget=power.budget(input,Plan::OFF).unwrap();
prop_assert!(budget.available()<=MAX_TOTAL_UA);
if load_ua>=4_500_000||ocv_uv<=3_050_000{prop_assert_eq!(budget.available(),0);}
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
        let f = c.apply(&mut b, &h, PULSE, SUPPLY);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.available(&mut b, &h, PULSE, SUPPLY);
        hw::testing::assert_send(&f);
        println!("available {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &h, 0);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let f = c.wait_ramp(&mut b, &h, true);
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
