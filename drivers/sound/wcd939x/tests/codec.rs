//! Startup, paths, supplies, alerts and recovery against the model.
mod common;
use common::{
    Plan, adc, capture, clock, ear, empty, headphones, links, playback, rx, settings, started, swr,
    target, tx,
};
use hw::{Kind, NopHal, testing::ZeroMmio, time::ms};
use sim::{FlatRegs, Sim};
use soundwire::{Direction, Protocol};
use soundwire_model::{Memory, Model as Wire};
use wcd939x::{
    Bias, BiasMode, Capture, Clock, Controller, EarSource, Error, Events, Fault, Headphones, Input,
    Invalid, Mode, Playback, Power, Revision, Signals, State, Stream, Unsupported, regs as r,
};
use wcd939x_model::{Fault as Broken, Model, ModelConfig, Reset};
type Rig = (Sim<FlatRegs>, Controller, Wire<Model>, Wire<Memory>);
fn play(path: Playback) -> Rig {
    let (s, mut codec, mut tx) = started();
    let mut rx = rx();
    let plan = Plan::play(path);
    s.run(codec.play(&mut tx, &mut rx, &s, path, plan.routes()))
        .unwrap();
    assert_eq!(codec.playback(), Some(path));
    (s, codec, tx, rx)
}
fn stop((s, mut codec, mut tx, mut rx): Rig) -> Wire<Model> {
    s.run(codec.stop_playback(&mut tx, &mut rx, &s, empty()))
        .unwrap();
    let m = target(&mut tx);
    assert_eq!(m.hazards, 0);
    assert_eq!(m.value(r::HPH) & 0xf0, 0);
    assert_eq!(m.value(r::EAR), 0);
    assert_eq!(m.value(r::RX_SUPPLIES), 0);
    assert_eq!(m.value(r::CDC_ANA_CLK_CTL) & 7, 0);
    assert_eq!(m.value(r::CDC_DIG_CLK_CTL) & 7, 0);
    assert_eq!(m.value(r::CDC_COMP_CTL_0), 0);
    assert_eq!(m.value(r::RX_PATH_CFG2), 0);
    s.run(codec.stop(&mut tx, &s)).unwrap();
    assert_eq!(codec.state(), State::Stopped);
    tx
}
#[test]
fn startup_programs_the_die() {
    for (chip, status, revision, cfg0) in [
        (0x010e_0000, 0, Revision::V1p0, 5),
        (0x010e_0000, 2, Revision::V1p1, 5),
        (0x010e_0100, 2, Revision::V2p0, 7),
    ] {
        let s = clock();
        let mut tx = tx(ModelConfig { chip, status });
        let mut cfg = settings();
        cfg.surge = revision == Revision::V2p0;
        let mut codec = Controller::new(cfg).unwrap();
        s.run(codec.start(&mut tx, &s, links())).unwrap();
        assert_eq!(codec.detected().unwrap().revision, revision);
        assert_eq!(codec.links(), Some(links()));
        let m = target(&mut tx);
        assert_eq!(m.value(r::CFG0), cfg0);
        assert_eq!(
            m.value(r::SURGE_EN),
            0x19 | if cfg.surge { 0xc0 } else { 0 }
        );
        assert_eq!(m.value(r::BIAS), 0x80);
        assert_eq!(m.value(r::ZDET_BIAS_CTL), 0xc6);
        assert_eq!(m.value(r::HPH_OCP_CTL), 0x3a);
        assert_eq!(m.value(r::TXFE_ICTRL_STG2CASC_ULP), 0x14);
        assert_eq!(m.value(r::TXFE_ICTRL_STG2MAIN_ULP), 0x08);
        assert_eq!(m.value(r::RDAC_HD2_CTL_L.at(1, 1)), 0x95);
        for (reg, code) in [
            (r::MICB1, 11),
            (r::MICB2, 16),
            (r::MICB3, 26),
            (r::MICB4, 34),
        ] {
            assert_eq!(m.value(reg), code);
        }
        let masks: Vec<_> = (0..3).map(|i| m.value(r::INTR_MASK_0.at(i, 1))).collect();
        assert_eq!(masks, Events::PROTECTION.masks());
    }
}
#[test]
fn startup_refuses_unknown_silicon() {
    for (chip, error) in [
        (0, Error::Device(Fault::Identity(0))),
        (u32::MAX, Error::Device(Fault::Identity(u32::MAX))),
        (0x010e_0300, Error::Unsupported(Unsupported::Revision(3))),
    ] {
        let s = clock();
        let mut tx = tx(ModelConfig { chip, status: 0 });
        let mut codec = Controller::new(settings()).unwrap();
        assert_eq!(s.run(codec.start(&mut tx, &s, links())), Err(error));
        assert_eq!(codec.state(), State::Failed);
        assert_eq!(target(&mut tx).writes, []);
    }
}
#[test]
fn settings_are_checked_without_io() {
    let mut cfg = settings();
    cfg.micbias_mv[3] = 2900;
    assert_eq!(
        Controller::new(cfg).err(),
        Some(Error::Invalid(Invalid::Bias))
    );
    let mut cfg = settings();
    cfg.protection = Events::PRESS;
    assert_eq!(
        Controller::new(cfg).err(),
        Some(Error::Invalid(Invalid::Irq))
    );
}
#[test]
fn pulse_code_headphones() {
    let mut rig = play(playback());
    let m = target(&mut rig.2);
    assert_eq!(m.value(r::HPH) & 0xf0, 0xf0);
    assert_eq!(m.value(r::HPH) & 0x0c, 8);
    // Interpolators, droop for 9.6 MHz, double converter rate.
    assert_eq!(m.value(r::HPHL_RX_PATH_CFG0), 3);
    assert_eq!(m.value(r::HPHL_RX_PATH_CFG0.at(1, 2)), 6);
    assert_eq!(m.value(r::HPHL_RX_PATH_CFG1), 3);
    assert_eq!(m.value(r::TOP_CFG0), 2);
    assert_eq!(m.value(r::TOP_CLK_CFG), 0);
    // Left compands, right uses its register gain.
    assert_eq!(m.value(r::CDC_COMP_CTL_0), 2);
    assert_eq!(m.history(r::COMP_CTL0), [0x61, 0x63, 0x61]);
    assert_eq!(m.history(r::COMP_CTL0.at(1, 0x20)), []);
    assert_eq!(m.value(r::HPH_L_EN), 0x80);
    assert_eq!(m.value(r::HPH_L_EN.at(1, 3)), 0xa0);
    assert_eq!(m.value(r::PA_GAIN_CTL_L.at(1, 3)), 6);
    // Cancellation, bias and no watchdogs without a density clock.
    assert_eq!(m.value(r::RX_PATH_CFG2), 15);
    assert_eq!(m.value(r::HPHL_RX_PATH_SEC1.at(1, 4)), 0x83);
    assert_eq!(m.value(r::HPHL_RX_PATH_SEC0.at(1, 4)), 9);
    assert_eq!(m.value(r::HPHL_RX_PATH_SEC3), 0x4f);
    assert_eq!(m.value(r::RDAC_BIAS_LOHIFI), 0x64);
    assert_eq!(m.value(r::PDM_WD_CTL0), 0);
    assert_eq!(rig.1.enabled(), Events::PROTECTION);
    let mut tx = stop(rig);
    let m = target(&mut tx);
    assert_eq!(m.value(r::COMP_CTL0), 0x62);
    assert_eq!(m.value(r::PA_GAIN_CTL_L), 4);
    assert_eq!(m.value(r::RDAC_HD2_CTL_L), 0x81);
}
#[test]
fn power_modes_select_zones_and_levels() {
    for (mode, zone, level, hifi) in [
        (Mode::HUlp, 0x21, 12, false),
        (Mode::HLp, 0x1e, 4, false),
        // Linux clears the level again for this mode.
        (Mode::HLoHiFi, 0x1e, 0, true),
        (Mode::Ab, 0x1e, 12, false),
        (Mode::AbLp, 0x1e, 4, false),
        (Mode::AbLoHiFi, 0x1e, 4, true),
        (Mode::AbHiFi, 0x1e, 8, true),
    ] {
        let out = Headphones {
            crosstalk: None,
            ..headphones(mode, Stream::Pcm(Clock::Mhz11p2896))
        };
        let mut rig = play(Playback::Headphones(out));
        let m = target(&mut rig.2);
        assert_eq!(m.value(r::COMP_CTL12), zone, "{mode:?}");
        assert_eq!(m.value(r::HPH) & 0x0c, level, "{mode:?}");
        let supplies = m.value(r::RX_SUPPLIES);
        assert_eq!(supplies & 0x0c, if hifi { 0x0c } else { 0 }, "{mode:?}");
        assert_eq!(supplies & 2 != 0, !mode.tracking(), "{mode:?}");
        let low = mode == Mode::HUlp;
        assert_eq!(m.value(r::COMP_CTL17), if low { 12 } else { 0 });
        assert_eq!(m.value(r::REFBUFF_UHQA_CTL), if low { 5 } else { 0 });
        assert_eq!(
            m.value(r::TOP_CFG0),
            if mode == Mode::AbHiFi { 2 } else { 0 }
        );
        assert_eq!(m.value(r::TOP_CLK_CFG), 4);
        assert_eq!(m.value(r::HPHL_RX_PATH_CFG1.at(1, 2)), 2);
        assert_eq!(m.value(r::RX_PATH_CFG2), 0);
        let mut tx = stop(rig);
        assert_eq!(target(&mut tx).value(r::REFBUFF_UHQA_CTL), 0);
    }
}
#[test]
fn pulse_density_headphones() {
    let path = Playback::Headphones(headphones(Mode::HLp, Stream::Density));
    let expected = Signals::LEFT
        .with(Signals::RIGHT)
        .with(Signals::COMP_L)
        .with(Signals::CLASS_H);
    assert_eq!(path.signals(), Ok(expected));
    let mut rig = play(path);
    let m = target(&mut rig.2);
    assert_eq!(m.value(r::HPH) & 0xf0, 0xf0);
    assert_eq!(m.value(r::CDC_COMP_CTL_0), 2);
    // The macro interpolates, so the codec's receive block stays idle.
    assert_eq!(m.value(r::HPHL_RX_PATH_CFG0), 0);
    assert_eq!(m.history(r::COMP_CTL0), []);
    assert_eq!(m.value(r::RDAC_CLK_CTL1), 0);
    assert_eq!(m.history(r::REFBUFF_LP_CTL), [0x8f, 0x8e]);
    assert_eq!(m.value(r::PDM_WD_CTL0), 3);
    assert_eq!(m.value(r::PDM_WD_CTL0.at(1, 1)), 3);
    let dogs = Events::LEFT_WATCHDOG.with(Events::RIGHT_WATCHDOG);
    assert_eq!(rig.1.enabled(), Events::PROTECTION.with(dogs));
    let mut tx = stop(rig);
    assert_eq!(target(&mut tx).value(r::PDM_WD_CTL0), 0);
}
#[test]
fn earpiece_from_either_channel() {
    for (source, signal, select) in [
        (EarSource::Third, Signals::EAR, 0),
        (EarSource::First, Signals::LEFT, 1),
    ] {
        let path = ear(source);
        assert_eq!(path.signals(), Ok(signal));
        let mut rig = play(path);
        let m = target(&mut rig.2);
        assert_eq!(m.value(r::EAR), 0x80);
        assert_eq!(m.value(r::HPH) & 0xf0, 0);
        assert_eq!(m.value(r::CDC_EAR_PATH_CTL), select);
        assert_eq!(m.value(r::EAR_COMPANDER_CTL), 0x80 | 5 << 2 | 2);
        assert_eq!(m.value(r::EAR_DAC_CON), 0);
        assert_eq!(m.value(r::RX_SUPPLIES), 0xcf);
        assert_eq!(m.value(r::VNEG_CTRL_4) & 0xf0, 0xd0);
        assert!(rig.1.enabled().contains(Events::EAR_WATCHDOG));
        let mut tx = stop(rig);
        assert_eq!(target(&mut tx).value(r::EAR_DAC_CON), 0x80);
    }
}
#[test]
fn outputs_are_validated() {
    let base = headphones(Mode::HHiFi, Stream::Pcm(Clock::Mhz9p6));
    let error = |p: Headphones| Playback::Headphones(p).signals().unwrap_err();
    let invalid = Error::Invalid;
    let mut p = base;
    p.right.as_mut().unwrap().gain = 25;
    assert_eq!(error(p), invalid(Invalid::Gain));
    let mut p = base;
    p.right = None;
    assert_eq!(error(p), invalid(Invalid::Outputs));
    p.left = None;
    p.crosstalk = None;
    assert_eq!(error(p), invalid(Invalid::Outputs));
    let mut p = base;
    p.crosstalk.as_mut().unwrap()[1].scale = 32;
    assert_eq!(error(p), invalid(Invalid::Crosstalk));
    let Playback::Ear(mut e) = ear(EarSource::Third) else {
        unreachable!()
    };
    e.gain = 17;
    assert_eq!(Playback::Ear(e).signals(), Err(invalid(Invalid::Gain)));
}
#[test]
fn live_headphone_gain() {
    let (s, mut codec, mut tx, _rx) = play(playback());
    let change = |codec: &mut Controller, tx: &mut Wire<Model>, side, gain| {
        s.run(codec.headphone_gain(tx, &s, side, gain))
    };
    change(&mut codec, &mut tx, 1, 20).unwrap();
    assert_eq!(target(&mut tx).value(r::PA_GAIN_CTL_L.at(1, 3)), 20);
    let Some(Playback::Headphones(out)) = codec.playback() else {
        panic!("not playing")
    };
    assert_eq!(out.right.unwrap().gain, 20);
    for (side, gain, error) in [
        (0, 3, Invalid::Busy),
        (1, 25, Invalid::Gain),
        (2, 3, Invalid::State),
    ] {
        assert_eq!(
            change(&mut codec, &mut tx, side, gain),
            Err(Error::Invalid(error))
        );
    }
    assert_eq!(codec.state(), State::Running);
}
#[test]
fn stuck_amplifier_stops_the_codec() {
    let (s, mut codec, mut tx) = started();
    let mut rx = rx();
    target(&mut tx).fault = Some(Broken::Drop(r::HPH.offset));
    let plan = Plan::play(playback());
    let result = s.run(codec.play(&mut tx, &mut rx, &s, playback(), plan.routes()));
    assert_eq!(result, Err(Error::Device(Fault::Readback(r::HPH.offset))));
    assert_eq!(codec.state(), State::Failed);
    assert_eq!(codec.playback(), None);
}
#[test]
fn analog_and_digital_capture() {
    let (s, mut codec, mut tx) = started();
    let c = capture();
    let plan = Plan::record(c);
    s.run(codec.record(&mut tx, &s, c, plan.routes())).unwrap();
    assert_eq!(codec.capture(), Some(c));
    let m = target(&mut tx);
    // Converters one and two share a selector register.
    assert_eq!(m.value(r::TX_CH12_MUX), 1 | 2 << 3);
    assert_eq!(m.value(r::TX_CH12_MUX.at(1, 1)), 3 | 3 << 3);
    assert_eq!(m.value(r::CDC_TX_ANA_MODE_0_1), 0x55);
    assert_eq!(m.value(r::CDC_TX_ANA_MODE_0_1.at(1, 1)), 0x50);
    assert_eq!(m.value(r::TX_CH1) & 0x1f, 12);
    // High-pass holds pulse and end released.
    assert_eq!(m.value(r::TX_CH1.at(1, 1)) & 0x60, 0);
    assert_eq!(m.history(r::TX_CH1.at(3, 1)), [12, 0x2c, 0x0c]);
    // Three low power converters saturate the link at 9.6 MHz.
    assert_eq!(m.value(r::SWR_TX_CLK_RATE), 0);
    // DMIC6 takes the AMIC5 pins.
    assert_eq!(m.value(r::CDC_AMIC_CTL), 0x07);
    assert_eq!(m.value(r::CDC_DMIC1_CTL.at(3, 1)), 9);
    assert_eq!(m.value(r::CDC_DMIC_RATE_1_2.at(1, 1)), 0x31);
    assert_eq!(m.value(r::CDC_REQ_CTL), 2);
    for (supply, on) in [(0, true), (1, true), (2, false), (3, true)] {
        let mode = codec.bias_mode(Bias::ALL[supply]);
        assert_eq!(mode == BiasMode::On, on);
    }
    s.run(codec.adc_gain(&mut tx, &s, 3, 20)).unwrap();
    assert_eq!(target(&mut tx).value(r::TX_CH1.at(3, 1)), 20);
    for (adc, gain, error) in [
        (2, 3, Invalid::Inputs),
        (7, 3, Invalid::Inputs),
        (0, 21, Invalid::Gain),
    ] {
        assert_eq!(
            s.run(codec.adc_gain(&mut tx, &s, adc, gain)),
            Err(Error::Invalid(error))
        );
    }
    s.run(codec.stop_recording(&mut tx, &s, empty())).unwrap();
    let m = target(&mut tx);
    assert_eq!(m.value(r::CDC_TX_ANA_MODE_0_1), 0);
    assert_eq!(m.value(r::CDC_ANA_CLK_CTL), 0);
    assert_eq!(m.value(r::CDC_AMIC_CTL), 0x0f);
    assert_eq!(m.value(r::CDC_DMIC1_CTL.at(3, 1)), 1);
    assert_eq!(m.value(r::MICB4) & 0xc0, 0);
    assert_eq!(m.hazards, 0);
    s.run(codec.stop(&mut tx, &s)).unwrap();
}
#[test]
fn transmit_rate_follows_power_and_count() {
    let one = |power| [Some(adc(Input::In1, power)), None, None, None];
    let two = |a, b| {
        [
            Some(adc(Input::In1, a)),
            None,
            Some(adc(Input::In3, b)),
            None,
        ]
    };
    for (analog, code) in [
        (one(Power::HiFi), 0),
        (one(Power::LoHiFi), 0),
        (one(Power::Low), 0x11),
        (one(Power::Ulp1), 0x55),
        (one(Power::Ulp2), 0x66),
        (two(Power::Ulp1, Power::Ulp1), 0x33),
        (two(Power::Ulp2, Power::Ulp2), 0x55),
        (two(Power::Low, Power::Ulp1), 0),
        (two(Power::Normal, Power::Ulp2), 0),
    ] {
        let (s, mut codec, mut tx) = started();
        let c = Capture {
            analog,
            digital: 0,
            button: false,
            bias: 1,
        };
        let plan = Plan::record(c);
        s.run(codec.record(&mut tx, &s, c, plan.routes())).unwrap();
        assert_eq!(target(&mut tx).value(r::SWR_TX_CLK_RATE), code);
        s.run(codec.stop_recording(&mut tx, &s, empty())).unwrap();
        assert_eq!(target(&mut tx).value(r::SWR_TX_CLK_RATE), 0);
    }
}
#[test]
fn second_pair_has_a_left_gate() {
    for (digital, value) in [(0x04, 0x89), (0x08, 0x09), (0x0c, 0x89)] {
        let (s, mut codec, mut tx) = started();
        let c = Capture {
            analog: [None; 4],
            digital,
            button: false,
            bias: 0,
        };
        let plan = Plan::record(c);
        s.run(codec.record(&mut tx, &s, c, plan.routes())).unwrap();
        let m = target(&mut tx);
        assert_eq!(m.value(r::CDC_DMIC1_CTL.at(1, 1)), value);
        assert_eq!(m.value(r::CDC_DMIC_RATE_1_2), 0x31);
        assert_eq!(m.value(r::CDC_ANA_CLK_CTL), 0);
        s.run(codec.stop_recording(&mut tx, &s, empty())).unwrap();
        assert_eq!(target(&mut tx).value(r::CDC_DMIC1_CTL.at(1, 1)), 1);
    }
}
#[test]
fn inputs_are_validated() {
    let none = Capture {
        analog: [None; 4],
        digital: 0,
        button: false,
        bias: 0,
    };
    let with = |i: usize, input| {
        let mut c = none;
        c.analog[i] = Some(adc(input, Power::Normal));
        c
    };
    let button = |c| Capture { button: true, ..c };
    let digital = |c, digital| Capture { digital, ..c };
    for c in [
        none,
        // AMIC2 reaches the lower converters only.
        with(2, Input::In2),
        with(3, Input::In2),
        // Shared pins.
        digital(with(0, Input::In1), 1),
        digital(with(3, Input::In5), 0x80),
        // The button current needs AMIC2 on converter two.
        button(with(1, Input::In3)),
        button(with(0, Input::In2)),
        // It shares a channel with DMIC2.
        button(digital(with(1, Input::In2), 4)),
        Capture {
            bias: 16,
            ..with(0, Input::In1)
        },
    ] {
        assert_eq!(c.signals(), Err(Error::Invalid(Invalid::Inputs)), "{c:?}");
    }
    let mut loud = with(0, Input::In1);
    loud.analog[0].as_mut().unwrap().gain = 21;
    assert_eq!(loud.signals(), Err(Error::Invalid(Invalid::Gain)));
    assert_eq!(
        button(with(1, Input::In2)).signals(),
        Ok(Signals::ADC2.with(Signals::MBHC))
    );
}
#[test]
fn microphone_supply_votes() {
    let (s, mut codec, mut tx) = started();
    let bias = |codec: &mut Controller, tx: &mut Wire<Model>, mode| {
        s.run(codec.set_bias(tx, &s, Bias::Four, mode)).unwrap();
        target(tx).value(r::MICB4)
    };
    assert_eq!(bias(&mut codec, &mut tx, BiasMode::PullUp), 0xa2);
    assert_eq!(bias(&mut codec, &mut tx, BiasMode::On), 0x62);
    // A live change ramps through the pull-up.
    target(&mut tx).writes.clear();
    s.run(codec.adjust_voltage(&mut tx, &s, Bias::Four, 1800))
        .unwrap();
    assert_eq!(target(&mut tx).history(r::MICB4), [0xa2, 0x90, 0x50]);
    assert_eq!(codec.config().micbias_mv[3], 1800);
    target(&mut tx).writes.clear();
    s.run(codec.adjust_voltage(&mut tx, &s, Bias::Four, 1849))
        .unwrap();
    assert_eq!(target(&mut tx).history(r::MICB4), []);
    // Recording keeps the supply after the external vote goes away.
    let c = Capture {
        bias: 8,
        ..capture()
    };
    let plan = Plan::record(c);
    s.run(codec.record(&mut tx, &s, c, plan.routes())).unwrap();
    assert_eq!(bias(&mut codec, &mut tx, BiasMode::PullUp), 0x50);
    s.run(codec.stop_recording(&mut tx, &s, empty())).unwrap();
    assert_eq!(target(&mut tx).value(r::MICB4), 0x90);
    assert_eq!(
        s.run(codec.stop(&mut tx, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(bias(&mut codec, &mut tx, BiasMode::Off), 16);
    s.run(codec.stop(&mut tx, &s)).unwrap();
}
#[test]
fn routes_must_match_the_ports() {
    let (s, mut codec, mut tx) = started();
    let mut rx = rx();
    let route = Err(Error::Invalid(Invalid::Route));
    let good = Plan::play(playback());
    let mut wrong_port = Plan::play(playback());
    wrong_port.bindings[1].channel = 1;
    let mut missing = Plan::play(playback());
    missing.bindings.pop();
    let mut twice = Plan::play(playback());
    twice.bindings[2] = twice.bindings[1];
    let mut density = Plan::play(playback());
    for p in &mut density.paths {
        p.protocol = Protocol::Pdm;
    }
    let capture = Plan::new(Direction::Capture, Signals::ADC1);
    for bad in [&wrong_port, &missing, &twice, &density, &capture] {
        let result = s.run(codec.play(&mut tx, &mut rx, &s, playback(), bad.routes()));
        assert_eq!(result, route);
        assert_eq!(codec.state(), State::Running);
    }
    assert_eq!(target(&mut tx).writes, []);
    s.run(codec.play(&mut tx, &mut rx, &s, playback(), good.routes()))
        .unwrap();
    // A stop schedule may not mention the codec.
    let result = s.run(codec.stop_playback(&mut tx, &mut rx, &s, good.routes().schedule));
    assert_eq!(result, route);
    assert_eq!(
        s.run(codec.play(&mut tx, &mut rx, &s, playback(), good.routes())),
        Err(Error::Invalid(Invalid::Busy))
    );
}
#[test]
fn every_signal_has_one_place() {
    let mut rx = Vec::new();
    let mut tx = Vec::new();
    for (s, name, _) in Signals::ALL {
        let place = s.place().unwrap();
        let playback = Signals::ADC1.0 > s.0;
        let list = if playback { &mut rx } else { &mut tx };
        // The button current replaces the third digital microphone.
        assert_eq!(list.contains(&place), *s == Signals::MBHC, "{name}");
        list.push(place);
    }
    assert_eq!(Signals::NONE.place(), None);
    assert_eq!(Signals::LEFT.with(Signals::RIGHT).binding(), None);
}
#[test]
fn alerts_and_protection() {
    let (s, mut codec, mut tx, _rx) = play(playback());
    target(&mut tx).raise(Events::PRESS);
    let irq = s.run(codec.interrupts(&mut tx, &s)).unwrap();
    // A masked source stays latched and unreported.
    assert!(irq.active.is_empty() && irq.pending.is_empty());
    assert_eq!(s.run(codec.protect(&mut tx, &s, irq)), Ok(Events::NONE));
    assert_eq!(codec.state(), State::Running);
    let m = target(&mut tx);
    m.raise(Events::LEFT_SURGE);
    m.after_clear = Events::RIGHT_OCP;
    let irq = s.run(codec.interrupts(&mut tx, &s)).unwrap();
    assert_eq!(irq.active, Events::LEFT_SURGE);
    assert_eq!(irq.pending, Events::RIGHT_OCP);
    let faults = Events::LEFT_SURGE.with(Events::RIGHT_OCP);
    assert_eq!(s.run(codec.protect(&mut tx, &s, irq)), Ok(faults));
    assert_eq!(target(&mut tx).value(r::HPH) & 0xc0, 0);
    assert_eq!(codec.state(), State::Failed);
    assert_eq!(
        s.run(codec.interrupts(&mut tx, &s)),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn reset_and_restart() {
    let (s, mut codec, mut tx, _rx) = play(playback());
    s.run(codec.emergency_stop(&mut tx, &s)).unwrap();
    let die = tx.devices.get_mut(&links().tx).unwrap();
    let mut line = Reset::new(die);
    codec.hold_reset(&mut line, &s, Reset::LINE).unwrap();
    assert!(line.held());
    assert_eq!((codec.state(), codec.links()), (State::Failed, None));
    let before = s.now();
    s.run(codec.reset(&mut line, &s, Reset::LINE)).unwrap();
    assert!(s.now() - before >= ms(10));
    assert_eq!(line.tx.target.resets, 1);
    s.run(codec.start(&mut tx, &s, links())).unwrap();
    let mut rx = rx();
    let plan = Plan::play(playback());
    s.run(codec.play(&mut tx, &mut rx, &s, playback(), plan.routes()))
        .unwrap();
    let mut line = Reset::new(tx.devices.get_mut(&links().tx).unwrap());
    line.blocked = true;
    let gpio = Err(Error::Device(Fault::Gpio));
    assert_eq!(s.run(codec.reset(&mut line, &s, Reset::LINE)), gpio);
    assert_eq!(codec.hold_reset(&mut line, &s, Reset::LINE), gpio);
    codec.after_reset(&s);
    assert_eq!(codec.state(), State::Attached);
}
#[test]
fn lost_links_are_reported() {
    for playback_link in [false, true] {
        let (s, mut codec, mut tx) = started();
        let mut rx = rx();
        codec.bind_links(&tx, &rx, &s).unwrap();
        if playback_link {
            rx.cfg.remove = Some(rx.commands.len());
        } else {
            tx.cfg.remove = Some(tx.commands.len());
        }
        let plan = Plan::play(playback());
        let result = s.run(codec.play(&mut tx, &mut rx, &s, playback(), plan.routes()));
        assert_eq!(result, Err(Error::Gone));
        assert_eq!(result.unwrap_err().kind(), Kind::Gone);
        assert_eq!(codec.state(), State::Failed);
        codec.offline(&s);
        assert_eq!(codec.links(), None);
    }
}
#[test]
fn futures_are_send() {
    fn check(name: &str, f: &(impl Future + Send)) {
        hw::testing::assert_send(f);
        println!("{name} {}", size_of_val(f));
    }
    let mut codec = Controller::new(settings()).unwrap();
    let mut tx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let mut rx = qcom_swr::Controller::<_, 8>::new(ZeroMmio, None, swr()).unwrap();
    let (out, mic) = (Plan::play(playback()), Plan::record(capture()));
    let h = NopHal;
    check("start", &codec.start(&mut tx, &h, links()));
    let play = codec.play(&mut tx, &mut rx, &h, playback(), out.routes());
    check("play", &play);
    drop(play);
    let stop = codec.stop_playback(&mut tx, &mut rx, &h, empty());
    check("stop_playback", &stop);
    drop(stop);
    let record = codec.record(&mut tx, &h, capture(), mic.routes());
    check("record", &record);
    drop(record);
    check(
        "stop_recording",
        &codec.stop_recording(&mut tx, &h, empty()),
    );
    check("interrupts", &codec.interrupts(&mut tx, &h));
    check(
        "set_bias",
        &codec.set_bias(&mut tx, &h, Bias::One, BiasMode::On),
    );
    check("stop", &codec.stop(&mut tx, &h));
}
