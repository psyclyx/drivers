//! Charge limits, fault history and state transitions.
use bq25600::{Controller, Error, Fault, Invalid, Phase, State, Unsupported, wire};
use bq25600_model::{CONFIG, Charger, Fault as Inject, ModelConfig};
use i2c_model::{SimI2c, TargetBus};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn setup(cfg: ModelConfig) -> (Sim<FlatRegs>, SimI2c, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(CONFIG.addr, Charger::new(cfg))),
        Controller::new(CONFIG).unwrap(),
    )
}
fn dev(b: &mut SimI2c) -> &mut Charger {
    b.bus.target_mut(CONFIG.addr).unwrap()
}
#[test]
fn profile() {
    let (s, mut b, mut c) = setup(ModelConfig { id: 10, otg: false });
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    let id = s.run(c.start(&mut b, &s)).unwrap();
    assert!(id.d && id.revision == 2);
    assert_eq!(c.detected(), Some(id));
    assert!(!dev(&mut b).enabled());
    assert_eq!(
        &dev(&mut b).reg[..7],
        &[0x8b, 0xa, 0x8f, 0x12, 0x58, 0x2a, 0x65]
    );
    assert_eq!(dev(&mut b).writes[0], (wire::POWER, 10));
    s.run(c.enable(&mut b, &s)).unwrap();
    assert!(dev(&mut b).enabled());
    assert_eq!(dev(&mut b).writes.last().unwrap(), &(wire::POWER, 0x1a));
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Fast);
    s.run(c.kick(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).kicks, 1);
    let mut profile = CONFIG.profile;
    profile.input_ma = 150;
    profile.termination_ma = Some(260);
    profile.battery_mv = 4350;
    assert!(c.configure(profile).is_err());
    s.run(c.stop(&mut b, &s)).unwrap();
    assert!(!dev(&mut b).enabled());
    c.configure(profile).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    let r = dev(&mut b).reg;
    assert_eq!(r[0] & 31, 0);
    assert_eq!(r[3], 0x13);
    assert_eq!(r[4] >> 3, 14);
    assert_eq!(r[5] & 128, 128);
}
#[test]
fn probe() {
    for (cfg, why) in [
        (
            ModelConfig {
                id: 0x7f,
                otg: false,
            },
            Unsupported::Part(15),
        ),
        (ModelConfig { id: 0, otg: true }, Unsupported::Boost),
    ] {
        let (s, mut b, mut c) = setup(cfg);
        assert_eq!(s.run(c.start(&mut b, &s)), Err(Error::Unsupported(why)));
        assert!(s.run(c.stop(&mut b, &s)).is_err());
        assert_eq!(dev(&mut b).writes, []);
    }
}
#[test]
fn fitted_voltage_table_and_part_number_must_agree() {
    use bq25600::Variant::{Bq25600, Bq25601D};
    for (variant, part) in [(Bq25600, 2), (Bq25601D, 0), (Bq25601D, 1), (Bq25601D, 7)] {
        let (s, mut b, _) = setup(ModelConfig {
            id: part << 3,
            otg: false,
        });
        let mut c = Controller::with_variant(CONFIG, variant).unwrap();
        assert_eq!(
            s.run(c.start(&mut b, &s)),
            Err(Error::Unsupported(Unsupported::Part(part)))
        );
        assert_eq!(dev(&mut b).writes, []);
        assert!(c.detected().is_none());
    }
    let (s, mut b, _) = setup(ModelConfig {
        id: 0x13,
        otg: false,
    });
    let mut cfg = CONFIG;
    cfg.profile.battery_mv = 3847;
    assert!(Controller::new(cfg).is_err());
    let mut c = Controller::with_variant(cfg, Bq25601D).unwrap();
    let id = s.run(c.start(&mut b, &s)).unwrap();
    assert!(id.d && id.revision == 3);
    assert_eq!(dev(&mut b).reg[4] >> 3, 0);
    s.run(c.stop(&mut b, &s)).unwrap();
    for (mv, code) in [(4342, 14), (4343, 15), (4358, 15), (4359, 16), (4615, 24)] {
        cfg.profile.battery_mv = mv;
        c.configure(cfg.profile).unwrap();
        s.run(c.start(&mut b, &s)).unwrap();
        assert_eq!(dev(&mut b).reg[4] >> 3, code);
        assert_eq!(c.variant(), Bq25601D);
        s.run(c.stop(&mut b, &s)).unwrap();
    }
    for mv in [0, 3846, 4616, u16::MAX] {
        cfg.profile.battery_mv = mv;
        assert!(Controller::with_variant(cfg, Bq25601D).is_err());
        assert!(c.configure(cfg.profile).is_err());
    }
    assert_eq!(Bq25601D.voltage_mv(15), 4343);
    assert_eq!(Bq25601D.voltage_mv(31), 4615);
}
#[test]
fn failed_writes() {
    for reg in [wire::POWER, wire::INPUT] {
        let (s, mut b, mut c) = setup(ModelConfig::default());
        dev(&mut b).inject(Inject::Discard(reg));
        assert_eq!(
            s.run(c.start(&mut b, &s)),
            Err(Error::Device(Fault::Mismatch(reg)))
        );
        s.run(c.start(&mut b, &s)).unwrap();
        dev(&mut b).inject(Inject::Discard(reg));
        assert_eq!(
            s.run(c.enable(&mut b, &s)),
            Err(Error::Device(Fault::Mismatch(reg)))
        );
        assert_eq!(c.state(), State::Failed);
        s.run(c.stop(&mut b, &s)).unwrap();
        assert!(!dev(&mut b).enabled());
    }
    for fault in [
        Inject::Discard(wire::CURRENT),
        Inject::Reject(wire::CURRENT),
    ] {
        let (s, mut b, mut c) = setup(ModelConfig::default());
        dev(&mut b).inject(fault);
        let e = s.run(c.start(&mut b, &s)).unwrap_err();
        assert!(matches!(
            e,
            Error::Device(Fault::Mismatch(wire::CURRENT) | Fault::Bus(_))
        ));
        assert!(!dev(&mut b).enabled());
        assert_eq!(c.state(), State::Failed);
        assert!(s.run(c.enable(&mut b, &s)).is_err());
        s.run(c.start(&mut b, &s)).unwrap();
        dev(&mut b).reg[4] ^= 8;
        assert_eq!(
            s.run(c.enable(&mut b, &s)),
            Err(Error::Device(Fault::Mismatch(4)))
        );
        assert!(!dev(&mut b).enabled());
    }
}
#[test]
fn watchdog() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).alarm(8, 0);
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Device(Fault::Latched(8)))
    );
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    dev(&mut b).alarm(0x80, 0x25);
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert!(status.history.watchdog());
    assert_eq!(status.live.ntc(), 5);
    assert_eq!(status.live.charge(), 2);
    assert_eq!(c.state(), State::Failed);
    assert!(s.run(c.kick(&mut b, &s)).is_err());
}
#[test]
fn cancelled_destructive_status_needs_reconfiguration() {
    for active in [false, true] {
        // The peripheral has consumed the history by the time either
        // FAULT read completes, even if the adapter is then cancelled.
        for cut in [3, 4] {
            let (s, mut b, mut c) = setup(ModelConfig::default());
            s.run(c.start(&mut b, &s)).unwrap();
            if active {
                s.run(c.enable(&mut b, &s)).unwrap();
            }
            dev(&mut b).alarm(0x80, 0);
            let mut delayed = i2c_model::PauseAfter::new(b, cut);
            assert!(hw::exec::step(core::pin::pin!(c.status(&mut delayed, &s))).is_pending());
            let mut b = delayed.into_inner();
            assert!(!s.run(c.status(&mut b, &s)).unwrap().history.watchdog());
            assert_eq!(
                s.run(c.kick(&mut b, &s)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(
                s.run(c.enable(&mut b, &s)),
                Err(Error::Invalid(Invalid::State))
            );
            s.run(c.stop(&mut b, &s)).unwrap();
            s.run(c.start(&mut b, &s)).unwrap();
            s.run(c.enable(&mut b, &s)).unwrap();
            assert!(dev(&mut b).enabled());
        }
    }
}
#[test]
fn invalid_limits() {
    let mut cfg = CONFIG;
    cfg.profile.termination_ma = Some(0);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Profile))
    ));
    for (req, actual) in [
        (4335, 4304),
        (4336, 4304),
        (4351, 4304),
        (4352, 4352),
        (4368, 4368),
    ] {
        assert_eq!(wire::voltage_mv(wire::voltage_code(req).unwrap()), actual);
    }
}
proptest! {
    #[test]
    fn limits(v in 3856..=4624u16, ma in 60..=3000u16, mv in 3900..=5400u16, input in 100..=3200u16, newer in any::<bool>()){
        let (variant, v) = if newer { (bq25600::Variant::Bq25601D,v-9) } else { (bq25600::Variant::Bq25600,v) };
        let p=bq25600::Profile{battery_mv:v,charge_ma:ma,input_mv:mv,input_ma:input,..CONFIG.profile};
        let f=p.fields_for(variant).unwrap();
        for (_,mask,bits) in f{prop_assert_eq!(mask&bits,bits);}
        let code=f[1].2>>3;
        prop_assert!(variant.voltage_mv(code)<=v);
        prop_assert!(code==24||variant.voltage_mv(code+1)>v);
        prop_assert_eq!(u16::from(f[2].2)*60,ma/60*60);
        prop_assert_eq!((u16::from(f[3].2)+1)*100,input/100*100);
        prop_assert_eq!(u16::from(f[4].2&15)*100+3900,mv.div_ceil(100)*100);
    }
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut b = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.status(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("status {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
