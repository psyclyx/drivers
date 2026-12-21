//! Accessory sensing, analog conversion faults and register restoration.
mod common;
use common::{clock, headset, links, settings, started, target, tx};
use hw::{time::ms, wait::delay};
use proptest::prelude::*;
use wcd937x::{
    Bias, BiasMode, Controller, Error, Events, Fault, Impedance, Invalid, Jack, JackEvent, Load,
    Moisture, Mux, State, Wait,
    headset::{button_code, millivolts},
    impedance::{Range, compensate},
    regs as r,
};
use wcd937x_model::{Fault as Injection, ModelConfig};
const MID: u16 = 0x8500;
const LOW: u16 = 0x8488;
const OPEN: u16 = 0x8001;
#[test]
fn calibrated_levels() {
    let mut cfg = headset();
    assert_eq!(cfg.check(), Ok(()));
    assert_eq!(button_code(51), Ok(16));
    assert_eq!(button_code(799), Ok(0xfc));
    assert_eq!(button_code(800), Err(Error::Invalid(Invalid::Threshold)));
    assert_eq!(millivolts(60, 1800), Ok(750));
    assert_eq!(millivolts(255, 2850), Ok(5046));
    assert_eq!(cfg.classify(74, 1800), Jack::Headphone);
    assert_eq!(cfg.classify(75, 1800), Jack::Headset);
    assert_eq!(cfg.classify(1700, 1800), Jack::Headset);
    assert_eq!(cfg.classify(1701, 1800), Jack::LineOut);
    assert_eq!(cfg.classify(1800, 2700), Jack::Headset);
    cfg.vref_mv = 1750;
    assert!(cfg.check().is_err());
    cfg = headset();
    cfg.moisture = Moisture::K24;
    cfg.external = true;
    assert!(cfg.check().is_err());
    cfg.external = false;
    cfg.left_open = false;
    assert!(cfg.check().is_err());
}
#[test]
fn insertion_buttons_and_removal() {
    let (s, mut c, mut tx) = started();
    s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
    let model = target(&mut tx);
    assert_eq!(model.value(r::MBHC_NEW_INT_MECH_DET_CURRENT) & 0x1f, 8);
    assert_eq!(model.value(r::ANA_MBHC_BTN0.at(1, 1)) & 0xfc, 16);
    assert_eq!(model.value(r::ANA_MBHC_BTN0.at(7, 1)) & 0xfc, 240);
    model.adc[Mux::In2 as usize] = 48;
    model.plug(true);
    let active = s.run(c.interrupts(&mut tx, &s)).unwrap().active;
    assert_eq!(active, Events::SWITCH);
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, active)),
        Ok(JackEvent::Changed(Jack::Headset))
    );
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::On);
    assert_eq!(s.run(c.sample(&mut tx, &s, Mux::In2)), Ok(600));
    target(&mut tx).press(2);
    let active = s.run(c.interrupts(&mut tx, &s)).unwrap().active;
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, active)),
        Ok(JackEvent::None)
    );
    assert_eq!(c.pressed(), None);
    s.run(delay(&s, ms(250)));
    target(&mut tx).press(3);
    let active = s.run(c.interrupts(&mut tx, &s)).unwrap().active;
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, active)),
        Ok(JackEvent::Pressed(3))
    );
    assert_eq!(c.pressed(), Some(3));
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::RELEASE)),
        Ok(JackEvent::Released(3))
    );
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::RELEASE | Events::PRESS)),
        Ok(JackEvent::Tap(3))
    );
    target(&mut tx).plug(false);
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::SWITCH)),
        Ok(JackEvent::Changed(Jack::Absent))
    );
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::Off);
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    assert_eq!(c.enabled(), Events::PROTECTION);
    s.run(c.stop(&mut tx, &s)).unwrap();
}
#[test]
fn wet_contact_and_cross_connection() {
    let (s, mut c, mut tx) = started();
    let mut cfg = headset();
    cfg.ground_detect = true;
    cfg.moisture = Moisture::K84;
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    let model = target(&mut tx);
    model.moisture(true);
    model.plug(true);
    s.run(c.service_jack(&mut tx, &s, Events::SWITCH)).unwrap();
    assert_eq!(c.jack(), Jack::Wet);
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::Off);
    assert_eq!(
        s.run(c.impedance(&mut tx, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    let model = target(&mut tx);
    assert_eq!(
        model.value(r::MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL) & 4,
        4
    );
    assert_eq!(model.value(r::ANA_MBHC_MECH) & 0xc2, 0xc2);
    model.moisture(false);
    model.adc[Mux::Right as usize] = 12;
    s.run(c.service_jack(&mut tx, &s, Events::MOISTURE))
        .unwrap();
    assert_eq!(c.jack(), Jack::Reversed);
    target(&mut tx).adc[Mux::Right as usize] = 0;
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(c.jack(), Jack::Headphone);
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::Off);
    assert_eq!(
        target(&mut tx).value(r::MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL) & 4,
        0
    );
}
#[test]
fn threshold_headset_and_extension() {
    let (s, mut c, mut tx) = started();
    let mut cfg = headset();
    cfg.external = true;
    cfg.extension = true;
    cfg.allow_boost = true;
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    assert!(!c.enabled().contains(Events::SWITCH));
    target(&mut tx).adc[Mux::In2 as usize] = 145;
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(c.jack(), Jack::LineOut);
    assert_eq!(c.bias_mv(Bias::Two), 1800);
    assert!(c.enabled().contains(Events::LEGACY));
    target(&mut tx).boosted = Some(60);
    s.run(c.service_jack(&mut tx, &s, Events::LEGACY)).unwrap();
    assert!(c.enabled().contains(Events::ELECTRICAL));
    assert_eq!(c.jack(), Jack::Boosted);
    assert_eq!(c.bias_mv(Bias::Two), 2700);
    assert_eq!(target(&mut tx).value(r::ANA_MICB2), 0x62);
    assert_eq!(
        s.run(c.adjust_voltage(&mut tx, &s, Bias::Two, 2400)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(c.report_jack(&mut tx, &s, false)).unwrap();
    assert_eq!(c.bias_mv(Bias::Two), 1800);
    assert_eq!(target(&mut tx).value(r::ANA_MICB2), 0x10);
    s.run(c.set_bias(&mut tx, &s, Bias::Two, BiasMode::On))
        .unwrap();
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(c.jack(), Jack::LineOut);
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::On);
    assert_eq!(target(&mut tx).value(r::MBHC_NEW_CTL_1) & 0x80, 0);
}
#[test]
fn adc_failure_restores_fsm() {
    for fault in [Injection::AdcStuck, Injection::AdcTimeout] {
        let (s, mut c, mut tx) = started();
        s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
        s.run(c.set_bias(&mut tx, &s, Bias::Two, BiasMode::On))
            .unwrap();
        let regs = [r::ANA_MBHC_ELECT, r::MBHC_NEW_CTL_2, r::MBHC_NEW_CTL_1];
        let before = regs.map(|reg| target(&mut tx).value(reg));
        target(&mut tx).fault = Some(fault);
        let error = s
            .run_within(ms(25), c.sample(&mut tx, &s, Mux::In3))
            .unwrap()
            .unwrap_err();
        if fault == Injection::AdcTimeout {
            assert_eq!(error, Error::Device(Fault::Adc));
        } else {
            assert!(matches!(
                error,
                Error::Timeout {
                    waiting_for: Wait::Adc,
                    ..
                }
            ));
        }
        assert_eq!(regs.map(|reg| target(&mut tx).value(reg)), before);
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn adaptive_ramps_and_shunt() {
    let cases: &[(&[u16], Impedance)] = &[
        (
            &[MID, MID, MID],
            Impedance {
                left: Some(64),
                right: Some(64),
                load: Load::Stereo,
            },
        ),
        (
            &[MID, MID, 0x9c57],
            Impedance {
                left: Some(64),
                right: Some(64),
                load: Load::Mono,
            },
        ),
        (
            &[0x8d97, LOW, LOW, LOW],
            Impedance {
                left: Some(16),
                right: Some(16),
                load: Load::Stereo,
            },
        ),
        (
            &[MID, OPEN],
            Impedance {
                left: Some(64),
                right: None,
                load: Load::Mono,
            },
        ),
        (
            &[OPEN, OPEN, 0x8d97, LOW],
            Impedance {
                left: None,
                right: Some(16),
                load: Load::Mono,
            },
        ),
        (
            &[OPEN, OPEN, OPEN, OPEN],
            Impedance {
                left: None,
                right: None,
                load: Load::Open,
            },
        ),
    ];
    let (s, mut c, mut tx) = started();
    s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
    for &(codes, expected) in cases {
        target(&mut tx).ramps.extend(codes);
        assert_eq!(s.run(c.impedance(&mut tx, &s)), Ok(expected));
        assert_eq!(target(&mut tx).ramps.len(), 0);
        assert_eq!(target(&mut tx).value(r::HPH_SURGE_HPHLR_SURGE_EN), 0xd9);
        assert_eq!(target(&mut tx).value(r::ANA_MBHC_BTN0.at(7, 1)), 0xf0);
    }
}
#[test]
fn qfuse_and_ranges() {
    assert_eq!(Range::choose(Some(32_000)), Range::Medium);
    assert_eq!(Range::choose(Some(400_000)), Range::Medium);
    assert_eq!(Range::choose(Some(400_001)), Range::High);
    assert_eq!(Range::choose(Some(1_200_001)), Range::VeryHigh);
    assert_eq!(Range::Medium.milliohms(0), Err(Error::Device(Fault::Ramp)));
    assert_eq!(Range::Medium.milliohms(MID), Ok(Some(64_000)));
    assert_eq!(Range::High.milliohms(0x8064), Ok(Some(713_068)));
    let mut cfg = ModelConfig::default();
    cfg.fuses[23] = 0xa8;
    cfg.fuses[25] = 40;
    let s = clock();
    let mut tx = tx(cfg);
    let mut c = Controller::new(settings()).unwrap();
    s.run(c.start(&mut tx, &s, links())).unwrap();
    target(&mut tx).ramps.extend([MID, MID, MID]);
    let result = s.run(c.impedance(&mut tx, &s)).unwrap();
    assert_eq!(result.left, Some(71));
    assert_eq!(result.right, Some(58));
}
#[test]
fn faults_restore_surge_controls_and_buttons() {
    for fault in [
        Some(Injection::RampStuck),
        Some(Injection::DrainStuck),
        None,
    ] {
        let (s, mut c, mut tx) = started();
        let regs = [
            r::ANA_MBHC_ZDET,
            r::HPH_SURGE_HPHLR_SURGE_EN,
            r::HPH_PA_CTL2,
            r::ANA_MBHC_MECH,
            r::ANA_MBHC_ELECT,
            r::ANA_MBHC_BTN0.at(6, 1),
            r::MBHC_NEW_ZDET_ANA_CTL,
            r::MBHC_NEW_ZDET_RAMP_CTL,
        ];
        let before = regs.map(|reg| target(&mut tx).value(reg));
        let model = target(&mut tx);
        model.fault = fault;
        model
            .ramps
            .push_back(if fault.is_some() { MID } else { 0x8000 });
        let result = s.run_within(ms(30), c.impedance(&mut tx, &s)).unwrap();
        match fault {
            Some(Injection::RampStuck) => assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Ramp,
                    ..
                })
            )),
            Some(Injection::DrainStuck) => assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Drain,
                    ..
                })
            )),
            _ => assert_eq!(result, Err(Error::Device(Fault::Ramp))),
        }
        assert_eq!(before, regs.map(|reg| target(&mut tx).value(reg)));
    }
}
proptest! {
 #[test]
 fn correction_uses_sign(raw in 0u16..=u16::MAX,fuse in any::<u8>()){
 for range in [Range::Low,Range::Medium,Range::High,Range::VeryHigh]{
 if let Ok(Some(value))=range.milliohms(raw){
 prop_assert!(value<=100_000_000);
 let corrected=compensate(value,fuse);
 if fuse&0x80!=0{prop_assert!(corrected>=value/1000);}else{prop_assert!(corrected<=value/1000);}
 }
 }
 }
}

fn calibration(n: u8) -> Vec<u8> {
    let count = usize::from(n);
    let mut data = vec![0; 106 + count * 4];
    data[48..50].copy_from_slice(&1650u16.to_le_bytes());
    data[65] = n;
    for i in 0..count {
        let offset = 80 + 2 * count + 2 * i;
        data[offset..offset + 2].copy_from_slice(&(125 + 50 * i as u16).to_le_bytes());
    }
    data
}
#[test]
fn packed_calibration_and_active_thresholds() {
    let (s, mut c, mut tx) = started();
    let cfg = headset().calibrated(&calibration(3)).unwrap();
    assert_eq!(cfg.vref_mv, 1600);
    assert_eq!(cfg.buttons, 3);
    assert_eq!(&cfg.button_mv[..3], &[125, 175, 225]);
    let spare = r::ANA_MBHC_BTN0.at(3, 1);
    let prior = target(&mut tx).value(spare);
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    assert_eq!(target(&mut tx).value(spare), prior);
    assert_eq!(target(&mut tx).value(r::MBHC_NEW_CTL_2) & 3, 2);
    assert_eq!(target(&mut tx).value(r::ANA_MBHC_BTN0.at(2, 1)) & 0xfc, 72);
    target(&mut tx).adc[Mux::In2 as usize] = 48;
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    s.run(delay(&s, ms(250)));
    target(&mut tx).press(3);
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::PRESS)),
        Ok(JackEvent::None)
    );
    target(&mut tx).press(2);
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::PRESS)),
        Ok(JackEvent::Pressed(2))
    );
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    let cfg = headset().calibrated(&calibration(0)).unwrap();
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    s.run(delay(&s, ms(250)));
    assert_eq!(
        s.run(c.service_jack(&mut tx, &s, Events::PRESS)),
        Ok(JackEvent::None)
    );
}
#[test]
fn malformed_profile_rejected() {
    let mut data = calibration(8);
    for len in 0..118 {
        assert!(headset().calibrated(&data[..len]).is_err());
    }
    assert!(headset().calibrated(&data[..118]).is_ok());
    data[110..112].copy_from_slice(&(-1i16).to_le_bytes());
    assert!(headset().calibrated(&data).is_err());
    let mut data = calibration(1);
    data[48..50].copy_from_slice(&1300u16.to_le_bytes());
    assert!(headset().calibrated(&data).is_err());
    assert!(headset().calibrated(&calibration(9)).is_err());
    let mut cfg = headset();
    cfg.buttons = 9;
    assert!(cfg.check().is_err());
    cfg.buttons = 0;
    cfg.lineout_ohms = Some(0);
    assert!(cfg.check().is_err());
}
#[test]
fn automatic_impedance_reclassifies_only_headphones() {
    let (s, mut c, mut tx) = started();
    let mut cfg = headset();
    cfg.lineout_ohms = Some(6000);
    cfg.extension = true;
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    for (adc, expected) in [(0, Jack::LineOut), (48, Jack::Headset)] {
        let model = target(&mut tx);
        model.adc[Mux::In2 as usize] = adc;
        model.ramps.extend([0x8226, 0x8010, 0x8010, 0x8226]);
        model.plug(true);
        assert_eq!(
            s.run(c.service_jack(&mut tx, &s, Events::SWITCH)),
            Ok(JackEvent::Changed(expected))
        );
        let load = c.jack_impedance().unwrap();
        assert_eq!((load.left, load.right), (Some(6290), Some(6290)));
        assert!(load.line_out(6000));
        assert!(!load.line_out(6290));
        assert_eq!(
            target(&mut tx).value(r::ANA_MBHC_ZDET) & 2 != 0,
            expected == Jack::LineOut
        );
        s.run(c.report_jack(&mut tx, &s, false)).unwrap();
        assert!(c.jack_impedance().is_none());
    }
    target(&mut tx).adc[Mux::In2 as usize] = 0;
    target(&mut tx).ramps.extend([MID, OPEN]);
    assert_eq!(
        s.run(c.report_jack(&mut tx, &s, true)),
        Ok(JackEvent::Changed(Jack::Headphone))
    );
    assert!(!c.jack_impedance().unwrap().line_out(6000));
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    assert!(c.jack_impedance().is_none());
}
#[test]
fn partial_coefficient_settles_or_times_out_by_policy() {
    for reads in [0, 3] {
        let s = clock();
        let mut tx = tx(ModelConfig::default());
        let mut cfg = settings();
        cfg.timeouts.partial_reads = reads;
        let mut c = Controller::new(cfg).unwrap();
        s.run(c.start(&mut tx, &s, links())).unwrap();
        target(&mut tx).ramps.extend([0x4500; 3]);
        let at = s.now();
        let result = s.run_within(ms(40), c.impedance(&mut tx, &s)).unwrap();
        if reads == 0 {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Ramp,
                    ..
                })
            ));
        } else {
            let load = result.unwrap();
            assert_eq!((load.left, load.right), (Some(64), Some(64)));
            assert!(s.now().since(at) >= cfg.timeouts.partial_settle * 3 + cfg.timeouts.surge);
        }
        assert_eq!(target(&mut tx).value(r::HPH_SURGE_HPHLR_SURGE_EN), 0xd9);
    }
}
proptest! {
#[test]
fn variable_calibration_is_checked(data in prop::collection::vec(any::<u8>(),0..256)){
if let Ok(hs)=headset().calibrated(&data){
prop_assert!(hs.buttons<=8);
prop_assert!(data.len()>=106&&(data.len()>=86+usize::from(hs.buttons)*4));
prop_assert!(hs.check().is_ok());
}
}
}
