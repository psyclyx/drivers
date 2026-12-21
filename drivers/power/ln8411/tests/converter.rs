//! Voltage windows, sequencing, IRQ consumption and failure recovery.
use hw::time::ms;
use i2c_model::{Indexed, SimI2c};
use ln8411::{
    Adc, Controller, Error, Fault, Invalid, Ratio, Revision, Sample, Source, State, Unsupported,
    Wait,
    direct::{Loop, Phase, Request, Supply, Target},
    regs::{
        A1_WORKAROUND, ADC_CFG_2, ADC_CTRL, ADC_FN_DISABLE1, COMP_FLAG0, COMP_FLAG1, CTRL1,
        FAULT3_STS, IBUS_OCP, INT_FLAG, INT_STAT, LION_COMP_CTRL_2, LION_CTRL, PAUSE_ADC,
        PMID2OUT_OVP, PMID2OUT_UVP, REG_49, SC_DITHER_CTRL, VBAT_OVP, VUSB_OVP,
    },
    wire,
};
use ln8411_model::{CONFIG, ModelConfig, Pump, TARGET, USB};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn setup(cfg: ModelConfig) -> (Sim<FlatRegs>, SimI2c, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(Pump::new(cfg).bus()),
        Controller::new(CONFIG).unwrap(),
    )
}
fn dev(b: &mut SimI2c) -> &mut Pump {
    &mut b
        .bus
        .target_mut::<Indexed<Pump>>(CONFIG.addr)
        .unwrap()
        .device
}
fn off(b: &mut SimI2c) {
    let p = dev(b);
    assert_eq!(p.get(CTRL1), 0);
    assert_eq!(p.get(LION_CTRL), 0);
    assert_eq!(p.get(ADC_CFG_2) & PAUSE_ADC, 0);
    assert_eq!(p.get(ADC_CTRL) & 128, 0);
}
#[test]
fn reject_before_io() {
    let mut cfg = CONFIG;
    cfg.battery_ovp_uv += 1;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Limits))
    ));
    let (s, mut b, mut c) = setup(ModelConfig {
        id: 0,
        ..ModelConfig::default()
    });
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Unsupported(Unsupported::Id(0)))
    );
    assert_eq!(dev(&mut b).writes, [] as [(u8, u8); 0]);
    assert_eq!(
        s.run(c.stop(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn a1_channels_and_events() {
    let (s, mut b, _) = setup(ModelConfig {
        revision: 1,
        ..ModelConfig::default()
    });
    let mut cfg = CONFIG;
    cfg.adc = Adc {
        usb: true,
        wireless: true,
        battery_current: true,
        thermistor: true,
    };
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(c.revision(), Some(Revision::A1));
    let p = dev(&mut b);
    assert_eq!(p.get(ADC_FN_DISABLE1), 0);
    assert_eq!(p.get(PMID2OUT_OVP), 4);
    p.reg[INT_FLAG as usize] = 1;
    p.reg[COMP_FLAG0 as usize] = 32;
    p.reg[COMP_FLAG1 as usize] = 4;
    let flags = s.run(c.events(&mut b, &s)).unwrap();
    assert!(flags.under_current() && flags.converted());
    assert_eq!(flags.insertion, 1);
    assert_eq!(s.run(c.events(&mut b, &s)).unwrap().insertion, 0);
    let sample = s.run(c.sample(&mut b, &s)).unwrap();
    assert_eq!(sample.vbat_uv, 4_000_000);
    assert_eq!(sample.vusb_uv, Some(8_500_000));
    assert_eq!(sample.ibat_ua, Some(4_000_000));
    assert_eq!(sample.thermistor, Some(42));
    assert_eq!(sample.die_decic, 330);
    assert_eq!(dev(&mut b).get(LION_CTRL), 0);
}
#[test]
fn wired_cc_cv_and_taper() {
    let (s, mut b, mut c) = setup(ModelConfig {
        revision: 1,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).channels([1280, 1424, 0, 0, 0, 3360, 0, 0, 0]);
    let r = s.run(c.prepare(&mut b, &s, USB, TARGET)).unwrap();
    assert_eq!(
        r,
        Request {
            uv: 8_900_000,
            ua: 2_200_000
        }
    );
    assert_eq!(dev(&mut b).get(A1_WORKAROUND) & 2, 2);
    s.run(c.enable(&mut b, &s, r)).unwrap();
    let cc = s.run(c.tick(&mut b, &s, r)).unwrap();
    assert_eq!(cc.phase, Phase::ConstantCurrent);
    dev(&mut b).channels([1200, 1440, 0, 0, 0, 3470, 0, 0, 0]);
    let cv = s.run(c.tick(&mut b, &s, cc.request)).unwrap();
    assert_eq!(cv.phase, Phase::ConstantVoltage);
    dev(&mut b).channels([300, 1440, 0, 0, 0, 3480, 0, 0, 0]);
    let done = s.run(c.tick(&mut b, &s, cv.request)).unwrap();
    assert_eq!(done.phase, Phase::Done);
    assert_eq!(c.state(), State::Stopped);
    off(&mut b);
}
#[test]
fn wireless_and_fault_shutdown() {
    let (s, mut b, mut c) = setup(ModelConfig {
        inserted: Some(Source::Wireless),
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(c.revision(), Some(Revision::B0));
    let supply = Supply {
        source: Source::Wireless,
        max_uv: 20_000_000,
        max_uw: 45_000_000,
        ..USB
    };
    let target = Target {
        ratio: Ratio::Four,
        ..TARGET
    };
    let request = s.run(c.prepare(&mut b, &s, supply, target)).unwrap();
    assert_eq!(request.uv, 16_480_000);
    let p = dev(&mut b);
    assert_eq!(p.get(IBUS_OCP), 14);
    assert_eq!(p.get(CTRL1), 16);
    assert_eq!(p.get(VUSB_OVP), 0x8b);
    p.channels([1000, 2640, 0, 2640, 0, 3200, 0, 0, 0]);
    s.run(c.enable(&mut b, &s, request)).unwrap();
    let raised = s.run(c.tick(&mut b, &s, request)).unwrap();
    assert_eq!(raised.request.uv, request.uv + 40_000);
    dev(&mut b).reg[FAULT3_STS as usize] = 0x80;
    assert_eq!(
        s.run(c.monitor(&mut b, &s)),
        Err(Error::Device(Fault::Protection(0x8000_0000)))
    );
    assert_eq!(c.state(), State::Failed);
    off(&mut b);
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn reverse() {
    for revision in [1, 2] {
        let (s, mut b, mut c) = setup(ModelConfig {
            revision,
            inserted: None,
            ..ModelConfig::default()
        });
        s.run(c.start(&mut b, &s)).unwrap();
        s.run(c.reverse(&mut b, &s)).unwrap();
        let p = dev(&mut b);
        assert_eq!(p.get(CTRL1), 0xd0);
        assert_eq!(p.get(PMID2OUT_UVP), 4);
        assert_eq!(p.get(LION_COMP_CTRL_2), 0);
        assert_eq!(p.get(REG_49), 0x80);
        assert_eq!(c.state(), State::Reverse);
        assert!(s.run(c.monitor(&mut b, &s)).is_ok());
        s.run(c.stop(&mut b, &s)).unwrap();
        off(&mut b);
        assert_eq!(dev(&mut b).get(REG_49), 0);
    }
}
#[test]
fn charge_interlocks() {
    for i in 0..5 {
        let (s, mut b, mut c) = setup(ModelConfig {
            stuck_pump: i == 3,
            ..ModelConfig::default()
        });
        s.run(c.start(&mut b, &s)).unwrap();
        let mut r = s.run(c.prepare(&mut b, &s, USB, TARGET)).unwrap();
        match i {
            0 => dev(&mut b).reg[INT_STAT as usize] = 2,
            1 => r.ua += 50_000,
            2 => dev(&mut b).channels([0, 0, 0, 0, 0, 3200, 0, 0, 0]),
            3 => (),
            _ => dev(&mut b).channels([0, 1360, 0, 0, 0, 2200, 0, 0, 0]),
        }
        assert!(s.run(c.enable(&mut b, &s, r)).is_err());
        off(&mut b);
    }
}
#[test]
fn timeout_and_nak() {
    let (s, mut b, mut c) = setup(ModelConfig {
        stuck_adc: true,
        ..ModelConfig::default()
    });
    assert!(matches!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Conversion,
            ..
        })
    ));
    off(&mut b);
    dev(&mut b).cfg.stuck_adc = false;
    dev(&mut b).reject = Some(SC_DITHER_CTRL);
    assert!(matches!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Bus(_)))
    ));
    off(&mut b);
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).cfg.zero_status = true;
    assert!(matches!(
        s.run(c.status(&mut b, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Status,
            ..
        })
    ));
    b.vanish();
    assert_eq!(s.run(c.sample(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn cancellation_after_qb() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut b, &s)).unwrap();
    let request = s.run(c.prepare(&mut b, &s, USB, TARGET)).unwrap();
    assert!(
        s.run_within(ms(10), c.enable(&mut b, &s, request))
            .is_none()
    );
    assert_eq!(c.state(), State::Changing);
    assert_eq!(dev(&mut b).get(CTRL1), 0x48);
    assert_eq!(
        s.run(c.enable(&mut b, &s, request)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.stop(&mut b, &s)).unwrap();
    off(&mut b);
}
#[test]
fn dropped_protection_write() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    dev(&mut b).discard = Some(VBAT_OVP);
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Readback(VBAT_OVP)))
    );
    off(&mut b);
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    let req = Request {
        uv: 8_500_000,
        ua: 2_200_000,
    };
    {
        let f = c.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.prepare(&mut b, &h, USB, TARGET);
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &h, req);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.reverse(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("reverse {}", size_of_val(&f));
    }
    {
        let f = c.tick(&mut b, &h, req);
        hw::testing::assert_send(&f);
        println!("tick {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn representable(code in 0u8..32,oc in 0u8..16){
prop_assert_eq!(wire::ovp(4_450_000+u32::from(code)*25_000),Some(code));
prop_assert_eq!(wire::ocp(10_000_000+u32::from(oc)*500_000),Some(oc));
}
#[test]
fn cc_limits(max in 1_000_000u32..3_500_000, watts in 8_000_000u32..40_000_000, samples in prop::collection::vec(0..3_500_000u32,1..32)){
let supply=Supply{max_ua:max,max_uw:watts,..USB};
let target=Target{input_ua:2_000_000.min(max),..TARGET};
if let Ok(mut control)=Loop::new(supply,target,4_000_000){
for ibus_ua in samples{
let request=control.request();
prop_assert!(request.uv<=USB.max_uv && request.uv>=USB.min_uv);
prop_assert!(request.ua<=max);
prop_assert_eq!(request.uv%20_000,0);prop_assert_eq!(request.ua%50_000,0);
prop_assert!(u64::from(request.uv)*u64::from(request.ua)<=u64::from(watts)*1_000_000);
let sample=Sample{ibus_ua,vbus_uv:request.uv,vbat_uv:4_000_000,..Sample::decode(&[0;18],Adc::default())};
if control.advance(sample).is_err(){break}
}
}
}
}

#[test]
fn reset_and_flag_clear_finish_before_shutdown() {
    for (revision, settle) in [(1, 150), (2, 50)] {
        for (cut, ready) in [(10, settle), (settle + 1, settle + 5)] {
            let (sim, mut bus, mut ctrl) = setup(ModelConfig {
                revision,
                ..ModelConfig::default()
            });
            let start = sim.now();
            assert_eq!(sim.run_within(ms(cut), ctrl.start(&mut bus, &sim)), None);
            let before = bus.transfers;
            assert_eq!(
                sim.run_within(ms(ready - cut - 1), ctrl.stop(&mut bus, &sim)),
                None
            );
            assert_eq!(bus.transfers, before, "revision {revision} cut {cut}");
            assert_eq!(
                sim.run(ctrl.status(&mut bus, &sim)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(bus.transfers, before);
            sim.run(ctrl.stop(&mut bus, &sim)).unwrap();
            assert_eq!(sim.now().since(start), ms(ready + 60));
            off(&mut bus);
        }
    }
}

#[test]
fn lost_reset_completion_observes_full_delay() {
    for (revision, settle) in [(1, 150), (2, 50)] {
        let (sim, mut bus, mut ctrl) = setup(ModelConfig {
            revision,
            ..ModelConfig::default()
        });
        {
            let mut paused = i2c_model::PauseAfter::new(&mut bus, 5);
            let mut fut = core::pin::pin!(ctrl.start(&mut paused, &sim));
            assert!(hw::exec::step(fut.as_mut()).is_pending());
        }
        assert_eq!(
            dev(&mut bus).writes.last(),
            Some(&(ln8411::regs::TEST_MODE_CTRL, 1))
        );
        let start = sim.now();
        sim.run(ctrl.stop(&mut bus, &sim)).unwrap();
        assert_eq!(sim.now().since(start), ms(settle + 60));
        off(&mut bus);
    }
}

#[test]
fn pump_disable_must_precede_gate_release() {
    let (sim, mut bus, mut ctrl) = setup(ModelConfig::default());
    sim.run(ctrl.start(&mut bus, &sim)).unwrap();
    let request = sim.run(ctrl.prepare(&mut bus, &sim, USB, TARGET)).unwrap();
    sim.run(ctrl.enable(&mut bus, &sim, request)).unwrap();
    let previous = dev(&mut bus).get(CTRL1);
    assert_ne!(previous & ln8411::regs::CP_EN, 0);
    dev(&mut bus).discard = Some(CTRL1);
    assert_eq!(
        sim.run(ctrl.stop(&mut bus, &sim)),
        Err(Error::Device(Fault::Readback(CTRL1)))
    );
    assert_eq!(dev(&mut bus).get(CTRL1), previous);
    let start = sim.now();
    sim.run(ctrl.stop(&mut bus, &sim)).unwrap();
    assert_eq!(sim.now().since(start), ms(60));
    off(&mut bus);
}
