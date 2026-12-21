//! Startup, analog capture, playback, power and routing.
mod common;
use common::{
    Plan, capture, clock, empty, headset, links, playback, port, rx, settings, started, swr,
    target, tx,
};
use hw::{NopHal, testing::ZeroMmio, time::ms};
use proptest::prelude::*;
use soundwire::{Direction, Status};
use wcd937x::{
    Adc2, Bias, BiasMode, Controller, Ear, EarSource, Error, Events, Fault, Invalid, Mode, Signals,
    State, Unsupported, Variant, regs as r, route::pcm,
};
use wcd937x_model::{ModelConfig, Reset};

#[test]
fn reset_probe_and_rebind() {
    let s = clock();
    let mut link = tx(ModelConfig::default());
    let mut c = Controller::new(settings()).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(
        s.run(c.stop(&mut link, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    let start = s.now();
    let mut pin = Reset::new(link.devices.get_mut(&links().tx).unwrap());
    s.run(c.reset(&mut pin, &s, Reset::LINE)).unwrap();
    assert!(s.now().since(start) >= ms(15));
    assert_eq!(target(&mut link).resets, 1);
    for _ in 0..2 {
        s.run(c.start(&mut link, &s, links())).unwrap();
        let d = c.detected().unwrap();
        assert_eq!(d.variant, Variant::Wcd9375);
        assert_eq!(d.chip, 0x010a_0001);
        let die = target(&mut link);
        assert_eq!(die.value(r::SLEEP_CTL) & 0xce, 0xce);
        assert_eq!(die.value(r::ANA_BIAS), 0x80);
        assert_eq!(die.value(r::HPH_SURGE_HPHLR_SURGE_EN), 0xd9);
        assert_eq!(die.value(r::ANA_MICB1), 11);
        assert_eq!(die.value(r::ANA_MICB2), 16);
        assert_eq!(die.value(r::ANA_MICB3), 26);
        assert_eq!(c.enabled(), Events::PROTECTION);
        assert_eq!(
            s.run(c.start(&mut link, &s, links())),
            Err(Error::Invalid(Invalid::State))
        );
        s.run(c.stop(&mut link, &s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(c.links(), None);
        assert_eq!(target(&mut link).value(r::ANA_BIAS) & 0xc0, 0);
    }
    let mut pin = Reset::new(link.devices.get_mut(&links().tx).unwrap());
    pin.blocked = true;
    assert_eq!(
        s.run(c.reset(&mut pin, &s, Reset::LINE)),
        Err(Error::Device(Fault::Gpio))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn process_trim_and_die_limits() {
    let s = clock();
    let mut cfg = ModelConfig::new(Variant::Wcd9370);
    cfg.fuses[16] = 2;
    cfg.fuses[29] = 7;
    let mut link = tx(cfg);
    let mut c = Controller::new(settings()).unwrap();
    s.run(c.start(&mut link, &s, links())).unwrap();
    let d = c.detected().unwrap();
    assert_eq!(d.variant, Variant::Wcd9370);
    assert_eq!(d.sleep_trim(), 6);
    let die = target(&mut link);
    assert_eq!(die.value(r::SLEEP_CTL) & 0xe, 6);
    assert_eq!(die.value(r::BIAS_VBG_FINE_ADJ) & 0xf0, 0xb0);
    assert_eq!(die.value(r::HPH_NEW_INT_RDAC_GAIN_CTL) & 0xf0, 0x50);
    assert_eq!(die.value(r::HPH_NEW_INT_RDAC_HD2_CTL_L) & 0x1f, 4);
    assert_eq!(
        capture().signals(d.variant),
        Err(Error::Unsupported(Unsupported::Capture))
    );
    let mut a = capture();
    a.analog = 3;
    a.digital = 0;
    a.adc2 = Adc2::In3;
    assert_eq!(a.signals(d.variant), Ok(Signals::ADC1 | Signals::ADC2));
}
#[test]
fn unsupported_die_and_bad_configuration() {
    let s = clock();
    for (chip, fuse, error) in [
        (0, 0, Error::Device(Fault::Identity(0))),
        (u32::MAX, 10, Error::Device(Fault::Identity(u32::MAX))),
        (42, 14, Error::Unsupported(Unsupported::Variant(7))),
    ] {
        let mut cfg = ModelConfig {
            chip,
            ..ModelConfig::default()
        };
        cfg.fuses[0] = fuse;
        let mut link = tx(cfg);
        let mut c = Controller::new(settings()).unwrap();
        assert_eq!(s.run(c.start(&mut link, &s, links())), Err(error));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.detected(), None);
        assert_eq!(target(&mut link).writes.len(), 0);
    }
    let mut bad = settings();
    bad.micbias_mv[2] = 2851;
    assert!(matches!(
        Controller::new(bad),
        Err(Error::Invalid(Invalid::Bias))
    ));
    bad = settings();
    bad.protection |= Events::SWITCH;
    assert!(matches!(
        Controller::new(bad),
        Err(Error::Invalid(Invalid::Irq))
    ));
}
#[test]
fn microphone_votes_and_voltage_transition() {
    let (s, mut c, mut link) = started();
    s.run(c.set_bias(&mut link, &s, Bias::Two, BiasMode::On))
        .unwrap();
    assert_eq!(c.bias_mode(Bias::Two), BiasMode::On);
    let n = target(&mut link).writes.len();
    let at = s.now();
    s.run(c.adjust_voltage(&mut link, &s, Bias::Two, 2020))
        .unwrap();
    assert!(s.now().since(at) >= ms(2));
    assert_eq!(c.bias_mv(Bias::Two), 2000);
    let reg = r::ANA_MICB2.offset as u32;
    assert_eq!(
        target(&mut link).writes[n..],
        [(reg, 0x90), (reg, 0x94), (reg, 0x54)]
    );
    assert_eq!(
        s.run(c.adjust_voltage(&mut link, &s, Bias::Two, 999)),
        Err(Error::Invalid(Invalid::Bias))
    );
    s.run(c.set_bias(&mut link, &s, Bias::One, BiasMode::On))
        .unwrap();
    s.run(c.set_bias(&mut link, &s, Bias::Two, BiasMode::PullUp))
        .unwrap();
    assert_ne!(
        target(&mut link).value(r::DIGITAL_CDC_ANA_CLK_CTL) & 0x10,
        0
    );
    s.run(c.set_bias(&mut link, &s, Bias::One, BiasMode::Off))
        .unwrap();
    assert_eq!(
        target(&mut link).value(r::DIGITAL_CDC_ANA_CLK_CTL) & 0x10,
        0
    );
    assert_eq!(
        s.run(c.stop(&mut link, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(c.set_bias(&mut link, &s, Bias::Two, BiasMode::Off))
        .unwrap();
    s.run(c.stop(&mut link, &s)).unwrap();
}
#[test]
fn combined_paths_and_independent_clock_votes() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    let a = capture();
    let b = playback();
    assert_eq!(a.channels(), 4);
    let signals = Signals::ADC2 | Signals::ADC3 | Signals::DMIC0 | Signals::DMIC5 | Signals::MBHC;
    assert_eq!(a.signals(Variant::Wcd9375), Ok(signals));
    let input = Plan::new(Direction::Capture, signals);
    let output = Plan::new(Direction::Playback, b.signals().unwrap());
    s.run(c.set_bias(&mut tx, &s, Bias::One, BiasMode::PullUp))
        .unwrap();
    s.run(c.record(&mut tx, &s, a, input.routes())).unwrap();
    s.run(c.release_hold(&mut tx, &s, 3)).unwrap();
    assert_eq!(tx.devices[&links().tx].channels(port()), input.channels());
    assert_eq!(c.bias_mode(Bias::One), BiasMode::On);
    assert_eq!(c.capture(), Some(a));
    s.run(c.play(&mut tx, &mut rx, &s, b, output.routes()))
        .unwrap();
    assert_eq!(rx.devices[&links().rx].channels(port()), output.channels());
    assert_eq!(c.playback(), Some(b));
    assert_eq!(
        c.enabled(),
        Events::PROTECTION | Events::LEFT_WATCHDOG | Events::RIGHT_WATCHDOG
    );
    let die = target(&mut tx);
    assert_eq!(die.value(r::ANA_TX_CH2) & 0x9f, 0x8c);
    assert_eq!(die.value(r::ANA_TX_CH3), 0xce);
    assert_eq!(die.value(r::ANA_TX_CH3_HPF) & 0x40, 0);
    assert_eq!(die.value(r::TX_NEW_TX_CH2_SEL) & 0x80, 0);
    assert_eq!(die.value(r::DIGITAL_CDC_DMIC1_CTL) & 0x7f, 0x2a);
    assert_eq!(die.value(r::DIGITAL_CDC_DMIC1_CTL.at(1, 1)) & 8, 0);
    assert_eq!(die.value(r::DIGITAL_CDC_DMIC1_CTL.at(2, 1)) & 0x7f, 0x2a);
    assert_eq!(die.value(r::ANA_HPH) & 0xfc, 0xf8);
    assert_eq!(die.value(r::HPH_L_EN) & 0x3f, 12);
    assert_eq!(die.value(r::HPH_R_EN) & 0x3f, 0x2e);
    assert_eq!(die.value(r::DIGITAL_CDC_COMP_CTL_0) & 3, 2);
    assert_eq!(die.value(r::ANA_RX_SUPPLIES) & 0xcf, 0xcd);
    assert_eq!(
        s.run(c.stop(&mut tx, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(c.stop_recording(&mut tx, &s, empty())).unwrap();
    assert_eq!(tx.devices[&links().tx].channels(port()), 0);
    assert_eq!(c.bias_mode(Bias::One), BiasMode::PullUp);
    assert_eq!(target(&mut tx).value(r::DIGITAL_CDC_DIG_CLK_CTL), 0x0b);
    s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
        .unwrap();
    assert_eq!(rx.devices[&links().rx].channels(port()), 0);
    let die = target(&mut tx);
    assert_eq!(die.value(r::DIGITAL_CDC_DIG_CLK_CTL), 0);
    assert_eq!(die.value(r::DIGITAL_CDC_ANA_CLK_CTL), 0);
    assert_eq!(die.value(r::ANA_RX_SUPPLIES) & 0xcf, 0);
    assert_eq!(die.value(r::ANA_HPH) & 0xfc, 0);
    assert_eq!(c.enabled(), Events::PROTECTION);
}
#[test]
fn all_supply_modes_and_outputs() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    for (mode, expected) in [
        (Mode::HHiFi, 8),
        (Mode::AbHiFi, 8),
        (Mode::HUlp, 12),
        (Mode::Ab, 12),
        (Mode::HLp, 4),
        (Mode::HLoHiFi, 4),
    ] {
        let mut path = playback();
        path.mode = mode;
        path.right = None;
        path.ear = Some(Ear {
            source: EarSource::Left,
            compander: true,
            gain: 0,
        });
        let signals = path.signals().unwrap();
        assert_eq!(signals.contains(Signals::CLASS_H), mode.tracking());
        let plan = Plan::new(Direction::Playback, signals);
        let at = s.now();
        s.run(c.play(&mut tx, &mut rx, &s, path, plan.routes()))
            .unwrap();
        assert!(s.now().since(at) >= ms(7));
        let die = target(&mut tx);
        assert_eq!(die.value(r::ANA_HPH) & 0xc, expected);
        assert_eq!(die.value(r::ANA_EAR) & 0x80, 0x80);
        assert_eq!(die.value(r::ANA_RX_SUPPLIES) & 2 == 0, mode.tracking());
        assert!(c.enabled().contains(Events::LEFT_WATCHDOG));
        s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
            .unwrap();
        assert_eq!(target(&mut tx).value(r::ANA_EAR) & 0x80, 0);
    }
    for (ear, aux) in [(true, false), (false, true), (true, true)] {
        let mut path = playback();
        path.left = None;
        path.right = None;
        path.aux = aux;
        path.mode = Mode::Ab;
        path.ear = ear.then_some(Ear {
            source: EarSource::Aux,
            gain: 12,
            compander: false,
        });
        assert_eq!(path.signals(), Ok(Signals::AUX));
        let plan = Plan::new(Direction::Playback, Signals::AUX);
        s.run(c.play(&mut tx, &mut rx, &s, path, plan.routes()))
            .unwrap();
        let die = target(&mut tx);
        assert_eq!(die.value(r::AUX_AUXPA) & 0x80 != 0, aux);
        assert_eq!(die.value(r::ANA_EAR) & 0x80 != 0, ear);
        if ear {
            assert_eq!(die.value(r::ANA_EAR_COMPANDER_CTL) & 0xfc, 0xb0);
        }
        assert_eq!(c.enabled(), Events::PROTECTION | Events::AUX_WATCHDOG);
        s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
            .unwrap();
    }
}
#[test]
fn path_validation_before_io() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    let path = playback();
    let signals = path.signals().unwrap();
    let mut plan = Plan::new(Direction::Playback, signals);
    let n = tx.commands.len();
    plan.bindings[1].channel = 0;
    assert_eq!(
        s.run(c.play(&mut tx, &mut rx, &s, path, plan.routes())),
        Err(Error::Invalid(Invalid::Route))
    );
    plan = Plan::new(Direction::Playback, signals);
    plan.bindings[0].signal = Signals::LEFT | Signals::RIGHT;
    assert_eq!(
        plan.routes()
            .check(links().rx, Direction::Playback, signals),
        Err(Error::Invalid(Invalid::Route))
    );
    plan = Plan::new(Direction::Playback, signals);
    plan.bindings[0].channel = 8;
    assert!(
        plan.routes()
            .check(links().rx, Direction::Playback, signals)
            .is_err()
    );
    assert!(
        plan.routes()
            .check(links().rx, Direction::Capture, signals)
            .is_err()
    );
    let mut bad = capture();
    bad.gain[0] = 21;
    assert_eq!(
        s.run(c.record(&mut tx, &s, bad, plan.routes())),
        Err(Error::Invalid(Invalid::Gain))
    );
    bad = capture();
    bad.digital = 0x3f;
    assert_eq!(
        bad.signals(Variant::Wcd9375),
        Err(Error::Invalid(Invalid::Inputs))
    );
    let mut conflict = path;
    conflict.ear = Some(Ear {
        source: EarSource::Left,
        gain: 3,
        compander: false,
    });
    assert_eq!(conflict.signals(), Err(Error::Invalid(Invalid::Outputs)));
    conflict.aux = true;
    assert_eq!(conflict.signals(), Err(Error::Invalid(Invalid::Outputs)));
    assert_eq!(c.state(), State::Running);
    assert_eq!(tx.commands.len(), n);
    assert!(pcm(Direction::Capture, 48_000, 16, 4).is_ok());
    assert!(pcm(Direction::Capture, 44_100, 32, 1).is_err());
    assert!(pcm(Direction::Playback, 352_800, 24, 2).is_ok());
    assert!(pcm(Direction::Playback, 48_000, 20, 1).is_err());
}
#[test]
fn irq_acknowledges_active_and_preserves_new_arrivals() {
    let (s, mut c, mut tx) = started();
    let die = target(&mut tx);
    die.raise(Events::LEFT_OCP | Events::RIGHT_SURGE | Events::RELEASE);
    die.after_clear = Events::EAR_SHORT;
    assert_eq!(tx.devices[&links().tx].status(), Status::Alert);
    let report = s.run(c.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(report.active, Events::LEFT_OCP | Events::RIGHT_SURGE);
    assert_eq!(report.pending, Events::EAR_SHORT);
    assert_eq!(
        s.run(c.interrupts(&mut tx, &s)).unwrap().active,
        Events::EAR_SHORT
    );
    assert_eq!(tx.devices[&links().tx].status(), Status::Attached);
    assert_eq!(target(&mut tx).value(r::DIGITAL_INTR_STATUS_0), 2);
}
#[test]
fn restart_after_wait_failure() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    rx.devices.get_mut(&links().rx).unwrap().stalled = true;
    let path = playback();
    let plan = Plan::new(Direction::Playback, path.signals().unwrap());
    assert_eq!(
        s.run(c.play(&mut tx, &mut rx, &s, path, plan.routes())),
        Err(Error::Device(Fault::Bus(hw::Kind::Timeout)))
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.emergency_stop(&mut tx, &s)).unwrap();
    let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    s.run(c.reset(&mut pin, &s, Reset::LINE)).unwrap();
    s.run(c.start(&mut tx, &s, links())).unwrap();
    assert_eq!(c.state(), State::Running);
}
#[test]
fn futures() {
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let mut rx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let out = Plan::new(Direction::Playback, playback().signals().unwrap());
    let input = Plan::new(
        Direction::Capture,
        capture().signals(Variant::Wcd9375).unwrap(),
    );
    let h = NopHal;
    {
        let f = codec.start(&mut tx, &h, links());
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = codec.play(&mut tx, &mut rx, &h, playback(), out.routes());
        hw::testing::assert_send(&f);
        println!("play {}", size_of_val(&f));
    }
    {
        let f = codec.record(&mut tx, &h, capture(), input.routes());
        hw::testing::assert_send(&f);
        println!("record {}", size_of_val(&f));
    }
    {
        let f = codec.arm_headset(&mut tx, &h, headset());
        hw::testing::assert_send(&f);
        println!("headset {}", size_of_val(&f));
    }
    {
        let f = codec.service_jack(&mut tx, &h, Events::SWITCH);
        hw::testing::assert_send(&f);
        println!("plug {}", size_of_val(&f));
    }
    {
        let f = codec.impedance(&mut tx, &h);
        hw::testing::assert_send(&f);
        println!("impedance {}", size_of_val(&f));
    }
    {
        let f = codec.interrupts(&mut tx, &h);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let (s, mut receiver, mut port) = started();
        let irq = s.run(receiver.interrupts(&mut port, &s)).unwrap();
        {
            let f = receiver.service_jack_irq(&mut tx, &h, irq);
            hw::testing::assert_send(&f);
            println!("jack_irq {}", size_of_val(&f));
        }
        let f = receiver.protect(&mut tx, &h, irq);
        hw::testing::assert_send(&f);
        println!("protect {}", size_of_val(&f));
    }
    {
        let f = codec.output_gain(&mut tx, &rx, &h, wcd937x::Output::Right, 9);
        hw::testing::assert_send(&f);
        println!("output_gain {}", size_of_val(&f));
    }
    {
        let f = codec.adc_gain(&mut tx, &h, 1, 6);
        hw::testing::assert_send(&f);
        println!("adc_gain {}", size_of_val(&f));
    }
    {
        let f = codec.adc_power(&mut tx, &h, 1, wcd937x::Power::L0);
        hw::testing::assert_send(&f);
        println!("adc_power {}", size_of_val(&f));
    }
    {
        let f = codec.stop(&mut tx, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn signal_count(analog in 0u8..=7,digital in 0u8..=63,in2 in any::<bool>()){
 let mut input=capture();
 input.analog=analog;
 input.digital=digital;
 input.adc2=if in2{Adc2::In2}else{Adc2::In3};
 let signals=input.signals(Variant::Wcd9375);
 prop_assert_eq!(signals.is_ok(),(1..=4).contains(&input.channels()));
 if let Ok(found)=signals{
 prop_assert_eq!(found.0.count_ones(),u32::from(input.channels())+u32::from(in2&&analog&2!=0));
 }
 }
}

#[test]
fn independent_overcurrent_budgets_and_reset_on_power_cycle() {
    use wcd937x::Protection;
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    let mut cfg = settings();
    cfg.ocp_retries = 1;
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut tx, &s, links())).unwrap();
    let path = playback();
    let routes = Plan::new(Direction::Playback, path.signals().unwrap());
    for _ in 0..2 {
        s.run(c.play(&mut tx, &mut rx, &s, path, routes.routes()))
            .unwrap();
        for event in [Events::LEFT_OCP, Events::RIGHT_OCP] {
            target(&mut tx).raise(event);
            let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
            assert_eq!(
                s.run(c.protect(&mut tx, &s, irq)),
                Ok(Protection::Rearmed(event))
            );
            assert_eq!(target(&mut tx).value(r::HPH_OCP_CTL), 0x38);
            assert_eq!(c.state(), State::Running);
        }
        s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
            .unwrap();
    }
    s.run(c.play(&mut tx, &mut rx, &s, path, routes.routes()))
        .unwrap();
    let both = Events::LEFT_OCP | Events::RIGHT_OCP;
    target(&mut tx).raise(both);
    let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(
        s.run(c.protect(&mut tx, &s, irq)),
        Ok(Protection::Rearmed(both))
    );
    target(&mut tx).raise(Events::RIGHT_OCP);
    let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(
        s.run(c.protect(&mut tx, &s, irq)),
        Ok(Protection::Stopped(Events::RIGHT_OCP))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
}
#[test]
fn repeated_and_critical_indications_fail_closed() {
    use wcd937x::Protection;
    for (cause, pending, late) in [
        (Events::LEFT_OCP, Events::RIGHT_OCP, Events::NONE),
        (Events::LEFT_OCP, Events::NONE, Events::LEFT_OCP),
        (Events::LEFT_SURGE, Events::NONE, Events::NONE),
        (Events::EAR_SHORT, Events::NONE, Events::NONE),
        (Events::RIGHT_WATCHDOG, Events::NONE, Events::NONE),
    ] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let path = playback();
        let routes = Plan::new(Direction::Playback, path.signals().unwrap());
        s.run(c.play(&mut tx, &mut rx, &s, path, routes.routes()))
            .unwrap();
        target(&mut tx).raise(cause);
        target(&mut tx).after_clear = pending;
        let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
        target(&mut tx).raise(late);
        assert_eq!(
            s.run(c.protect(&mut tx, &s, irq)),
            Ok(Protection::Stopped(cause | pending | late))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
    }
}

#[test]
fn disabled_recovery_and_unrelated_interrupts() {
    use wcd937x::Protection;
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    let mut rx = rx();
    let mut cfg = settings();
    cfg.ocp_retries = 0;
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut tx, &s, links())).unwrap();
    let path = playback();
    let routes = Plan::new(Direction::Playback, path.signals().unwrap());
    s.run(c.play(&mut tx, &mut rx, &s, path, routes.routes()))
        .unwrap();
    let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(
        s.run(c.protect(&mut tx, &s, irq)),
        Ok(Protection::Unrelated)
    );
    target(&mut tx).raise(Events::LEFT_OCP);
    let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(
        s.run(c.protect(&mut tx, &s, irq)),
        Ok(Protection::Stopped(Events::LEFT_OCP))
    );
    assert_eq!(target(&mut tx).value(r::HPH_OCP_CTL), 0x28);
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn a_high_impedance_line_stays_classified_during_playback() {
    let (s, mut c, mut tx) = started();
    let mut cfg = headset();
    cfg.lineout_ohms = Some(6000);
    s.run(c.arm_headset(&mut tx, &s, cfg)).unwrap();
    target(&mut tx).ramps.extend([0x8001; 4]);
    let result = s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(result, wcd937x::JackEvent::Changed(wcd937x::Jack::LineOut));
    let mut rx = rx();
    let path = playback();
    let routes = Plan::new(Direction::Playback, path.signals().unwrap());
    s.run(c.play(&mut tx, &mut rx, &s, path, routes.routes()))
        .unwrap();
    target(&mut tx).ramps.extend([0x8500; 3]);
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(target(&mut tx).ramps.len(), 3);
    assert_eq!(c.jack(), wcd937x::Jack::LineOut);
    s.run(c.stop_playback(&mut tx, &mut rx, &s, empty()))
        .unwrap();
    s.run(c.report_jack(&mut tx, &s, true)).unwrap();
    assert_eq!(target(&mut tx).ramps.len(), 0);
    assert_eq!(c.jack(), wcd937x::Jack::Headphone);
}

#[test]
fn cancelled_reset_forgets_the_old_schedules_but_keeps_power_locked() {
    use hw::time::us;
    for released in [false, true] {
        let (s, mut c, mut tx) = started();
        let t = c.config().timeouts;
        let limit = if released { t.reset + us(1) } else { us(1) };
        {
            let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
            assert!(
                s.run_within(limit, c.reset_checked(&mut pin, &s, Reset::LINE))
                    .is_none()
            );
            assert_eq!(Reset::LINE.read(&pin), Ok(!released));
        }
        assert_eq!(c.state(), State::Reset);
        assert_eq!(c.detected(), None);
        assert_eq!(c.links(), None);
        assert_eq!(c.enabled(), Events::NONE);
        assert_eq!(
            s.run(c.start(&mut tx, &s, links())),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(c.emergency_stop(&mut tx, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
        let before = s.now();
        s.run(c.reset_checked(&mut pin, &s, Reset::LINE)).unwrap();
        assert_eq!(s.now().since(before), t.reset + t.boot);
        assert_eq!(c.state(), State::Attached);
        s.run(c.start(&mut tx, &s, links())).unwrap();
    }
}

#[test]
fn failed_checked_reset_and_external_recovery() {
    let (s, mut c, mut tx) = started();
    let t = c.config().timeouts;
    let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    pin.blocked = true;
    assert_eq!(
        s.run(c.reset_checked(&mut pin, &s, Reset::LINE)),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.links(), None);
    pin.blocked = false;
    s.run(Reset::LINE.pulse_checked(&mut pin, &s, t.reset, t.boot))
        .unwrap();
    c.after_reset(&s);
    assert_eq!(c.state(), State::Attached);
    s.run(c.start(&mut tx, &s, links())).unwrap();
    let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    let raw = c.reset(&mut pin, &NopHal, Reset::LINE);
    hw::testing::assert_send(&raw);
    println!("reset {}", size_of_val(&raw));
    drop(raw);
    let checked = c.reset_checked(&mut pin, &NopHal, Reset::LINE);
    hw::testing::assert_send(&checked);
    println!("reset_checked {}", size_of_val(&checked));
}

#[test]
fn dsp_loss_with_live_analog_paths_retires_both_links() {
    for reachable in [false, true] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let a = capture();
        let b = playback();
        let input = Plan::new(Direction::Capture, a.signals(Variant::Wcd9375).unwrap());
        let output = Plan::new(Direction::Playback, b.signals().unwrap());
        s.run(c.record(&mut tx, &s, a, input.routes())).unwrap();
        s.run(c.play(&mut tx, &mut rx, &s, b, output.routes()))
            .unwrap();
        assert_ne!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
        if reachable {
            s.run(c.emergency_stop(&mut tx, &s)).unwrap();
            assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
        }
        let at_loss = tx.commands.len();
        let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
        pin.blocked = !reachable;
        let result = c.hold_reset_checked(&mut pin, &s, Reset::LINE);
        assert_eq!(result, if reachable { Ok(()) } else { Err(Error::Gone) });
        assert_eq!(Reset::LINE.read(&pin), Ok(reachable));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.links(), None);
        assert_eq!(c.detected(), None);
        assert_eq!(c.playback(), None);
        assert_eq!(c.capture(), None);
        assert_eq!(c.enabled(), Events::NONE);
        assert_eq!(c.bias_mode(Bias::One), BiasMode::Off);
        assert_eq!(
            s.run(c.start(&mut tx, &s, links())),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(c.emergency_stop(&mut tx, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(tx.commands.len(), at_loss);
        let mut pin = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
        c.hold_reset_checked(&mut pin, &s, Reset::LINE).unwrap();
        assert_eq!(Reset::LINE.read(&pin), Ok(true));
        s.run(c.reset_checked(&mut pin, &s, Reset::LINE)).unwrap();
        rx.devices.get_mut(&links().rx).unwrap().reset();
        s.run(c.start(&mut tx, &s, links())).unwrap();
        assert_eq!(c.enabled(), Events::PROTECTION);
        assert_eq!(c.capture(), None);
        assert_eq!(c.playback(), None);
        assert_eq!(tx.devices[&links().tx].channels(port()), 0);
        assert_eq!(rx.devices[&links().rx].channels(port()), 0);
        s.run(c.stop(&mut tx, &s)).unwrap();
    }
}
