//! Bias handoff, rail coupling, timing, suspend and fault recovery.
use core::{
    pin::pin,
    task::{Context, Waker},
};
use hw::time::{ms, us};
use proptest::prelude::*;
use qcom_lcdb::{
    Config, Controller, Delay, Error, Event, Fault, Invalid, Outputs, Profile, Pull, Rail, Retries,
    Skip, SoftStart, StageSettings, State, Wake, WakePeriod,
    regs::{
        HWEN_RDY_BIT, LCDB_AUTO_TOUCH_WAKE_CTL, LCDB_BST_ILIM_CTL, LCDB_BST_PD_CTL,
        LCDB_BST_SS_CTL, LCDB_BST_VREG_OK_CTL, LCDB_CONFIG_SEL, LCDB_ENABLE_CTL1,
        LCDB_LDO_FORCE_PD_CTL, LCDB_LDO_ILIM_CTL1, LCDB_LDO_ILIM_CTL2, LCDB_LDO_PD_CTL,
        LCDB_LDO_SOFT_START_CTL, LCDB_LDO_VREG_OK_CTL, LCDB_NCP_ILIM_CTL1, LCDB_NCP_ILIM_CTL2,
        LCDB_NCP_OUTPUT_VOLTAGE, LCDB_NCP_PD_CTL, LCDB_NCP_SOFT_START_CTL, LCDB_PS_CTL,
        LCDB_PWRUP_PWRDN_CTL, MODULE_EN_BIT,
    },
    wire::{self, bias_uv},
};
use qcom_lcdb_model::{CONFIG, Injection, Model, ModelConfig, PAGE};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
fn setup(cfg: Config, m: ModelConfig) -> (Sim<FlatRegs>, TargetBus, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = TargetBus::default().with(PAGE, Model::new(m));
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    (s, b, c)
}
fn dev(b: &mut TargetBus) -> &mut Model {
    b.target::<Model>(PAGE).unwrap()
}
#[test]
fn handoff() {
    let (s, mut b, mut c) = setup(
        CONFIG,
        ModelConfig {
            control: MODULE_EN_BIT,
            selectors: [40, 21, 0x80 | 7],
            ..ModelConfig::default()
        },
    );
    let snapshot = c.detected().unwrap();
    assert!(snapshot.enabled && snapshot.symmetric);
    assert_eq!(
        snapshot.voltages.outputs,
        Outputs {
            ldo: 5_500_000,
            ncp: 5_500_000
        }
    );
    assert_eq!(snapshot.timings.ready(Retries::LINUX).poll, us(3552));
    assert_eq!(c.state(), State::Active);
    s.run(c.enable(&mut b, &s)).unwrap();
    assert!(b.log.iter().all(|e| !e.2));
    assert_eq!(
        s.run(c.configure(&mut b, &s, Profile::default())),
        Err(Invalid::State.into())
    );
    s.run(c.disable(&mut b, &s)).unwrap();
    s.run(c.configure(
        &mut b,
        &s,
        Profile {
            symmetry: Some(false),
            ..Profile::default()
        },
    ))
    .unwrap();
    assert_eq!(dev(&mut b).reg(LCDB_NCP_OUTPUT_VOLTAGE), 21);
    let mut c = Controller::new(CONFIG).unwrap();
    let mut b = TargetBus::default().with(
        PAGE,
        Model::new(ModelConfig {
            control: HWEN_RDY_BIT,
            ..ModelConfig::default()
        }),
    );
    assert_eq!(s.run(c.start(&mut b, &s)), Err(Fault::External.into()));
}
#[test]
fn all_steps_converge() {
    for a in 0..32 {
        for b in 0..32 {
            let mut pair = Outputs {
                ldo: bias_uv(a),
                ncp: bias_uv(b),
            };
            let target = Outputs {
                ldo: bias_uv(b),
                ncp: bias_uv(a),
            };
            for _ in 0..4 {
                let next = pair.step(target).unwrap();
                assert!(next.ldo.abs_diff(pair.ldo) <= wire::STEP);
                assert!(next.ncp.abs_diff(pair.ncp) <= wire::STEP);
                pair = next;
            }
            assert_eq!(pair, target);
        }
    }
    assert_eq!(wire::output(4_900_001, 4_949_999), None);
    assert_eq!(wire::output(4_900_001, 4_950_000).unwrap().selector, 10);
}
proptest! {
#[test]
fn boost_headroom(a in any::<u8>(),b in any::<u8>(),margin in 150_000u32..=275_000){
let outputs=Outputs{ldo:bias_uv(a),ncp:bias_uv(b)};
let v=outputs.voltages(margin).unwrap();
prop_assert!(v.boost>=outputs.ldo.max(outputs.ncp)+margin);
let [boost,ldo,ncp]=v.codes().unwrap();
prop_assert_eq!(qcom_lcdb::Voltages::decode(boost,ldo,ncp),v);
}
}
#[test]
fn trim_and_tracking() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    let mut profile = Profile {
        up: Some(Delay::Ms4),
        down: Some(Delay::Ms1),
        sequence: Some(3),
        skip: Some(Skip::Ma70),
        symmetry: Some(true),
        wake: Some(Wake {
            on: WakePeriod::Ms32,
            off: WakePeriod::Ms16,
        }),
        boost: StageSettings {
            limit_ma: Some(1390),
            soft_start: Some(SoftStart::Ms2),
            pull: Some(Pull::Strong),
        },
        ldo: StageSettings {
            limit_ma: Some(262),
            soft_start: Some(SoftStart::Ms1),
            pull: Some(Pull::Disabled),
        },
        ncp: StageSettings {
            limit_ma: Some(811),
            soft_start: Some(SoftStart::None),
            pull: Some(Pull::Weak),
        },
    };
    b.log.clear();
    assert_eq!(
        s.run(c.configure(&mut b, &s, profile)),
        Err(Invalid::Profile.into())
    );
    assert_eq!(
        b.log,
        [] as [(spmi::Peripheral, u8, bool, std::vec::Vec<u8>); 0]
    );
    profile.ncp.limit_ma = Some(801);
    s.run(c.configure(&mut b, &s, profile)).unwrap();
    for (r, v) in [
        (LCDB_AUTO_TOUCH_WAKE_CTL, 11),
        (LCDB_PWRUP_PWRDN_CTL, 9),
        (LCDB_CONFIG_SEL, 3),
        (LCDB_BST_ILIM_CTL, 0x85),
        (LCDB_LDO_ILIM_CTL1, 0x83),
        (LCDB_LDO_ILIM_CTL2, 3),
        (LCDB_NCP_ILIM_CTL1, 0x82),
        (LCDB_NCP_ILIM_CTL2, 2),
        (LCDB_PS_CTL, 0x82),
    ] {
        assert_eq!(dev(&mut b).reg(r), v, "{r:#x}");
    }
    assert_eq!(c.timings().soft, [3, 2, 0]);
    assert_eq!(
        s.run(c.set_outputs(
            &mut b,
            &s,
            Outputs {
                ldo: 5_000_000,
                ncp: 5_500_000
            }
        )),
        Err(Invalid::Symmetry.into())
    );
    let setting = s
        .run(c.set_voltage(&mut b, &s, Rail::Ncp, 4_925_000, 5_000_000))
        .unwrap();
    assert_eq!(setting.uv, 4_950_000);
    assert_eq!(
        dev(&mut b).voltages().outputs,
        Outputs {
            ldo: setting.uv,
            ncp: setting.uv
        }
    );
}
#[test]
fn live_rail_order_and_ramp() {
    let (s, mut b, mut c) = setup(
        Config {
            ramp: true,
            ..CONFIG
        },
        ModelConfig::default(),
    );
    let now = s.now();
    s.run(c.enable(&mut b, &s)).unwrap();
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert!(status.ready && status.ldo_ready && status.ncp_ready);
    assert_eq!(s.now().since(now), us(14552));
    for pair in [
        Outputs {
            ldo: 4_000_000,
            ncp: 6_000_000,
        },
        Outputs {
            ldo: 6_000_000,
            ncp: 4_000_000,
        },
        Outputs {
            ldo: 4_000_000,
            ncp: 4_000_000,
        },
    ] {
        s.run(c.set_outputs(&mut b, &s, pair)).unwrap();
        assert_eq!(dev(&mut b).voltages().outputs, pair);
    }
    assert_eq!(dev(&mut b).low_boost, 0);
    assert_eq!(dev(&mut b).voltages().boost, 4_700_000);
    let now = s.now();
    s.run(c.disable(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(now), ms(10));
    s.run(c.enable(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(now), us(23552));
    assert_eq!(dev(&mut b).unforced, 0);
}

#[test]
fn wake_round_trip_and_interrupted_restore() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    s.run(c.enable(&mut b, &s)).unwrap();
    let regs = [
        LCDB_BST_SS_CTL,
        LCDB_NCP_SOFT_START_CTL,
        LCDB_LDO_SOFT_START_CTL,
        LCDB_PWRUP_PWRDN_CTL,
        LCDB_BST_VREG_OK_CTL,
        LCDB_BST_PD_CTL,
        LCDB_LDO_PD_CTL,
        LCDB_NCP_PD_CTL,
        LCDB_LDO_VREG_OK_CTL,
    ];
    let prior = regs.map(|r| dev(&mut b).reg(r));
    s.run(c.touch_wake(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Wake);
    assert_eq!(
        regs.map(|r| dev(&mut b).reg(r)),
        [0x44, 0, 0, 0, 0, 2, 2, 2, 2]
    );
    assert_eq!(dev(&mut b).reg(LCDB_ENABLE_CTL1), HWEN_RDY_BIT);
    s.run(c.enable(&mut b, &s)).unwrap();
    assert_eq!(regs.map(|r| dev(&mut b).reg(r)), prior);
    s.run(c.touch_wake(&mut b, &s)).unwrap();
    dev(&mut b).inject(Injection::Ignore(LCDB_BST_VREG_OK_CTL));
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Fault::Readback(LCDB_BST_VREG_OK_CTL).into())
    );
    assert_eq!(c.state(), State::Changing);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(regs.map(|r| dev(&mut b).reg(r)), prior);
}
#[test]
fn short_circuit_budget() {
    let (s, mut b, mut c) = setup(
        Config {
            retries: Retries {
                short: 1,
                ..Retries::LINUX
            },
            ..CONFIG
        },
        ModelConfig::default(),
    );
    s.run(c.enable(&mut b, &s)).unwrap();
    dev(&mut b).inject(Injection::Transient);
    assert_eq!(s.run(c.on_irq(&mut b, &s)), Ok(Event::Spurious));
    for event in [Event::Restarted, Event::Restarted, Event::Locked] {
        dev(&mut b).inject(Injection::Short);
        assert_eq!(s.run(c.on_irq(&mut b, &s)), Ok(event));
        if event == Event::Restarted && c.state() == State::Active {
            s.advance(ms(1001));
            s.run(c.touch_wake(&mut b, &s)).unwrap();
        }
    }
    assert_eq!(c.state(), State::Locked);
    assert_eq!(dev(&mut b).reg(LCDB_ENABLE_CTL1), 0);
    assert_eq!(
        s.run(c.clear_lockout(&mut b, &s)),
        Err(Invalid::Lockout.into())
    );
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(s.run(c.enable(&mut b, &s)), Err(Invalid::Lockout.into()));
    s.advance(ms(1000));
    dev(&mut b).inject(Injection::Stuck(true));
    assert_eq!(
        s.run(c.clear_lockout(&mut b, &s)),
        Err(Invalid::Lockout.into())
    );
    dev(&mut b).inject(Injection::Stuck(false));
    s.run(c.clear_lockout(&mut b, &s)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
}
#[test]
fn timeout_and_persistent_short() {
    let (s, mut b, mut c) = setup(
        CONFIG,
        ModelConfig {
            startup: None,
            ..ModelConfig::default()
        },
    );
    assert!(matches!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.state(), State::Idle);
    assert_eq!(dev(&mut b).reg(LCDB_ENABLE_CTL1), 0);
    dev(&mut b).inject(Injection::Stuck(true));
    assert_eq!(s.run(c.enable(&mut b, &s)), Err(Fault::Short.into()));
    assert_eq!(c.state(), State::Idle);
    dev(&mut b).vanish();
    assert_eq!(s.run(c.voltages(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn cancel_during_discharge() {
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    s.run(c.enable(&mut b, &s)).unwrap();
    {
        let mut f = pin!(c.disable(&mut b, &s));
        assert!(
            f.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(c.state(), State::Changing);
    assert_eq!(dev(&mut b).reg(LCDB_LDO_FORCE_PD_CTL), 0x81);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).reg(LCDB_LDO_FORCE_PD_CTL), 0);
    assert_eq!(c.state(), State::Stopped);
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
        let f = c.configure(&mut b, &h, Profile::default());
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.touch_wake(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("touch_wake {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("on_irq {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn coupled_vote() {
    use regulator::Level;
    let (s, mut b, mut c) = setup(CONFIG, ModelConfig::default());
    assert_eq!(s.run(c.level(&mut b, &s, 2)), Err(Invalid::Level(2).into()));
    s.run(c.level(&mut b, &s, 1)).unwrap();
    assert_eq!(c.state(), State::Active);
    s.run(c.level(&mut b, &s, 0)).unwrap();
    assert_eq!(c.state(), State::Idle);
    s.run(c.level(&mut b, &s, 1)).unwrap();
    {
        let mut f = pin!(c.level(&mut b, &s, 0));
        assert!(
            f.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(c.state(), State::Changing);
    s.run(c.level(&mut b, &s, 0)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(dev(&mut b).reg(LCDB_LDO_FORCE_PD_CTL), 0);
    s.run(c.level(&mut b, &s, 0)).unwrap();
}
