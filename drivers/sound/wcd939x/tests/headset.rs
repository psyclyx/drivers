//! Accessory detection and buttons behind the USB-C switch.
mod common;
use common::{Plan, contacts, empty, headset, playback, rx, started, target};
use hw::{NopHal, testing::ZeroMmio, time::ms};
use proptest::prelude::*;
use wcd939x::{
    Bias, BiasMode, Button, Controller, Error, Events, Fault, Headset, Invalid, Jack, Mux, State,
    Wait,
    headset::{button_code, millivolts},
    regs as r,
};
use wcd939x_model::Fault as Broken;

const THRESHOLD: Error = Error::Invalid(Invalid::Threshold);
#[test]
fn levels_scale_with_the_supply() {
    let cfg = headset();
    assert_eq!(cfg.check(), Ok(()));
    assert_eq!(button_code(51), Ok(16));
    assert_eq!(button_code(800), Err(THRESHOLD));
    assert_eq!(millivolts(60, 1800), Ok(750));
    assert_eq!(millivolts(60, 900), Err(Error::Invalid(Invalid::Bias)));
    for (mv, bias, jack) in [
        (74, 1800, Jack::Headphone),
        (75, 1800, Jack::Headset),
        (1701, 1800, Jack::LineOut),
        (2550, 2700, Jack::Headset),
        (2551, 2700, Jack::LineOut),
    ] {
        assert_eq!(cfg.classify(mv, bias), jack, "{mv} mV at {bias}");
    }
    // The board gives its own interval for its 2.7 V supply.
    let board = Headset {
        mic_mv: [112, 2600],
        reference_mv: 2700,
        ..cfg
    };
    assert_eq!(board.check(), Ok(()));
    assert_eq!(board.classify(111, 2700), Jack::Headphone);
    assert_eq!(board.classify(2600, 2700), Jack::Headset);
    assert_eq!(board.classify(1734, 1800), Jack::LineOut);
    // Both headphone contacts have to carry the supply.
    assert!(cfg.crossed(151, 151, 2700));
    assert!(!cfg.crossed(151, 150, 2700));
}
#[test]
fn thresholds_are_checked() {
    let good = headset();
    for bad in [
        Headset {
            vref_mv: 1750,
            ..good
        },
        Headset {
            vref_mv: 1300,
            ..good
        },
        Headset { buttons: 9, ..good },
        Headset {
            plug_debounce: 16,
            ..good
        },
        Headset {
            button_debounce: 4,
            ..good
        },
        Headset {
            mic_mv: [100, 100],
            ..good
        },
        Headset {
            mic_mv: [75, 1801],
            ..good
        },
        Headset {
            button_mv: [800; 8],
            ..good
        },
    ] {
        assert_eq!(bad.check(), Err(THRESHOLD));
    }
}
#[test]
fn headset_with_buttons() {
    let (s, mut c, mut tx) = started();
    assert_eq!(
        s.run(c.connect(&mut tx, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
    let m = target(&mut tx);
    // Quiet until the port controller reports an accessory.
    assert_eq!(m.value(r::MBHC_MECH), 0x25);
    assert_eq!(m.value(r::CTL_1), 0x02);
    assert_eq!(m.value(r::CTL_2) & 0x0f, 3);
    assert_eq!(m.value(r::MBHC_BTN0.at(1, 1)), 16);
    assert_eq!(m.value(r::MECH_DET_CURRENT), 0x18);
    assert_eq!(c.jack(), Jack::Absent);
    contacts(&mut tx, 0, 0, 48);
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::Headset));
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::On);
    assert_eq!(
        c.enabled(),
        Events::PROTECTION | Events::PRESS | Events::RELEASE
    );
    let m = target(&mut tx);
    assert_eq!(m.value(r::PA_CTL2), 0x50);
    assert_eq!(m.value(r::ZDET_BIAS_CTL), 0x46);
    assert_eq!(m.value(r::CTL_1) & 0x84, 0x84);
    assert_eq!(s.run(c.sample(&mut tx, &s, Mux::In2)), Ok(600));
    target(&mut tx).press(3);
    let irq = s.run(c.interrupts(&mut tx, &s)).unwrap().active;
    assert_eq!(irq, Events::PRESS);
    assert_eq!(
        s.run(c.buttons(&mut tx, &s, irq)),
        Ok(Some(Button::Pressed(3)))
    );
    assert_eq!(c.pressed(), Some(3));
    assert_eq!(
        s.run(c.buttons(&mut tx, &s, Events::RELEASE)),
        Ok(Some(Button::Released(3)))
    );
    assert_eq!(s.run(c.buttons(&mut tx, &s, Events::RELEASE)), Ok(None));
    assert_eq!(
        s.run(c.buttons(&mut tx, &s, Events::PRESS | Events::RELEASE)),
        Ok(Some(Button::Tap(3)))
    );
    assert_eq!(s.run(c.disconnect(&mut tx, &s)), Ok(Jack::Headset));
    assert_eq!(c.jack(), Jack::Absent);
    assert_eq!(c.enabled(), Events::PROTECTION);
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::Off);
    let m = target(&mut tx);
    assert_eq!(m.value(r::CTL_1) & 0x80, 0);
    assert_eq!(m.value(r::MBHC_MECH), 0x25);
    assert_eq!(m.value(r::ZDET_BIAS_CTL), 0xc6);
    assert_eq!(
        s.run(c.stop(&mut tx, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    s.run(c.stop(&mut tx, &s)).unwrap();
    assert_eq!(target(&mut tx).hazards, 0);
}
#[test]
fn swapped_contacts_turn_around() {
    let (s, mut c, mut tx) = started();
    s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
    contacts(&mut tx, 20, 20, 0);
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::Reversed));
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::Off);
    assert_eq!(c.enabled(), Events::PROTECTION);
    // The caller flips the USB switch and asks again.
    contacts(&mut tx, 0, 0, 60);
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::Headset));
    contacts(&mut tx, 0, 0, 0);
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::Headphone));
    contacts(&mut tx, 0, 0, 0xff);
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::LineOut));
    assert_eq!(c.enabled(), Events::PROTECTION);
}
#[test]
fn other_votes_and_playback_stay() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
    s.run(c.set_bias(&mut tx, &s, Bias::Two, BiasMode::PullUp))
        .unwrap();
    let plan = Plan::play(playback());
    s.run(c.play(&mut tx, &mut rx, &s, playback(), plan.routes()))
        .unwrap();
    // Swapped contacts cannot be told apart from the music.
    contacts(&mut tx, 20, 20, 48);
    target(&mut tx).writes.clear();
    assert_eq!(s.run(c.connect(&mut tx, &s)), Ok(Jack::Headset));
    assert_eq!(target(&mut tx).history(r::PA_CTL2), [0x50]);
    s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
        .unwrap();
    s.run(c.disarm_headset(&mut tx, &s)).unwrap();
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::PullUp);
    assert_eq!(target(&mut tx).hazards, 0);
}
#[test]
fn failed_conversion_restores_the_block() {
    for fault in [Broken::AdcStuck, Broken::AdcTimeout] {
        let (s, mut c, mut tx) = started();
        s.run(c.arm_headset(&mut tx, &s, headset())).unwrap();
        s.run(c.set_bias(&mut tx, &s, Bias::Two, BiasMode::On))
            .unwrap();
        let regs = [r::MBHC_ELECT, r::CTL_2, r::CTL_1];
        let before = regs.map(|reg| target(&mut tx).value(reg));
        target(&mut tx).fault = Some(fault);
        let error = s
            .run_within(ms(25), c.sample(&mut tx, &s, Mux::In3))
            .unwrap()
            .unwrap_err();
        if fault == Broken::AdcTimeout {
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
fn futures_are_send() {
    let mut c = Controller::new(common::settings()).unwrap();
    let mut tx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, common::swr()).unwrap();
    {
        let f = c.connect(&mut tx, &NopHal);
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
    let f = c.disconnect(&mut tx, &NopHal);
    hw::testing::assert_send(&f);
    println!("disconnect {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn classes_are_ordered(raw in any::<u8>(), bias in 1000u16..=2850) {
        let cfg = headset();
        let mv = millivolts(raw, bias).unwrap();
        let rank = |jack| match jack {
            Jack::Headphone => 0,
            Jack::Headset => 1,
            Jack::LineOut => 2,
            _ => unreachable!(),
        };
        if let Some(next) = raw.checked_add(1) {
            let higher = millivolts(next, bias).unwrap();
            prop_assert!(rank(cfg.classify(mv, bias)) <= rank(cfg.classify(higher, bias)));
        }
    }
}
