//! Sink probing, fallback and HPD service.
mod common;
use common::*;
use dp::Drive;
use dp::Lanes;
use dp::Link;
use dp::Pattern;
use dp::Rate;
use dp::alt::Pin;
use dp::dpcd as d;
use exynos_dp::{
    Action, Config, Controller, Error, Fault, Invalid, Quality, Request, State, Test, Unsupported,
    Wait, regs as r,
};
use exynos_dp_model::{Fault as F, ModelConfig, resources};

#[test]
fn probe_extended_receiver_and_train_hbr3() {
    let (s, mut c) = world();
    s.with_device(|m, _| {
        let sink = m.sink_mut();
        sink.write(0, &[0x12, 6, 2]);
        sink.write(14, &[0x80]);
        sink.write(d::EXT_REV, &[0x14, 0x22, 0xc4, 0x81]);
        sink.write(d::DSC_SUPPORT, &[1]);
    });
    bring_up(&s, &mut c);
    let caps = s.run(c.probe(&s)).unwrap();
    assert!(caps.dsc && caps.fec);
    let t = s.run(c.train(&s, &mut resources(&s))).unwrap();
    assert_eq!(t.link, SOURCE);
    assert_eq!(t.equalizer, Pattern::Tps4);
    assert_eq!(t.levels, [Drive::request(5); 4]);
    assert_eq!(t.attempts, 1);
    s.with_device(|m, _| {
        assert_eq!(m.get(r::DIV_HPD), 80_000);
        assert_eq!(m.get(r::DIV_AUX), 39);
        assert_eq!(m.get(r::DIV_AUX_MAN), 19);
        assert_eq!(m.get(r::DIV_GTC), 39_999);
        assert_eq!(m.get(r::PCS_DATAPATH), 0xf_0f0f);
        assert_eq!(m.get(r::PCS), 0x304);
        assert_eq!(m.get(r::PCS_LANES), 0x3210);
        assert_eq!(m.get(r::HDCP13_HIDDEN), 3);
        assert_eq!(m.sink().get(d::SET_POWER), 1);
        assert_eq!(m.sink().get(d::LINK_BW_SET), 30);
        assert_eq!(m.sink().get(d::LINK_BW_SET + 1), 0x84);
        assert_eq!(m.sink().get(d::DOWNSPREAD_CTRL), 16);
        assert_eq!(m.sink().get(d::TRAINING_PATTERN_SET), 0);
        assert_eq!(m.sink().get(d::TRAINING_LANE0_SET), 9);
        assert_eq!(m.sink().get(d::FEC_CONFIGURATION), 1);
        assert!(
            m.sink()
                .requests()
                .iter()
                .any(|q| q.address == d::TRAINING_PATTERN_SET && q.data == [7])
        );
    });
    s.run(c.sink_power(&s, false)).unwrap();
    s.with_device(|m, _| assert_eq!(m.sink().get(d::SET_POWER), 2));
    assert_eq!(c.state(), State::Standby);
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Invalid::State.into())
    );
    s.run(c.sink_power(&s, true)).unwrap();
    assert_eq!(c.state(), State::Aux);
    s.run(c.train(&s, &mut resources(&s))).unwrap();
    clean(&s, &mut c);
}
#[test]
fn controller_refuses_invalid_clock_and_lanes_without_access() {
    let (s, _) = world();
    for cfg in [
        Config {
            osc_mhz: 0,
            ..config()
        },
        Config::new(Pin::D, SOURCE),
        Config {
            timeouts: exynos_dp::Timeouts {
                attempts: 0,
                ..fast()
            },
            ..config()
        },
    ] {
        assert!(matches!(
            Controller::new(s.mmio(), cfg),
            Err(Error::Invalid(_))
        ));
    }
    assert_eq!(s.trace().len(), 0);
}
#[test]
fn two_lane_routing_and_legacy_patterns() {
    for (rev, flags, p) in [(0x11, 0, Pattern::Tps2), (0x12, 64, Pattern::Tps3)] {
        let cfg = Config {
            pin: Pin::D,
            source: Link {
                lanes: Lanes::Two,
                ..SOURCE
            },
            invert_aux: true,
            ..config()
        };
        let (s, mut c) = world_with(&cfg, ModelConfig::default());
        s.with_device(|m, _| m.sink_mut().write(0, &[rev, 20, 1 | flags, 0]));
        train(&s, &mut c);
        let t = c.trained().unwrap();
        assert_eq!(t.equalizer, p);
        assert_eq!(t.link, Link::new(Rate::Hbr2, Lanes::One));
        assert_eq!(t.levels[1..], [Drive::ZERO; 3]);
        s.with_device(|m, _| {
            assert_eq!(m.get(r::PCS_DATAPATH), 0x3_0303);
            assert_eq!(m.get(r::MAIN_LANES), 1);
            assert_eq!(m.get(r::AUX_CONTROL) & 2, 2);
        });
        clean(&s, &mut c);
    }
}
#[test]
fn fallback_tries_each_rate_before_reducing_lanes() {
    let (s, mut c) = world();
    s.with_device(|m, _| {
        m.inject(F::LaneLimit(2));
        m.inject(F::ClockRate(Rate::Hbr2));
        m.inject(F::Equalization(Rate::Hbr));
        m.inject(F::NoFec);
    });
    train(&s, &mut c);
    let t = c.trained().unwrap();
    assert_eq!(t.link.lanes, Lanes::Two);
    assert_eq!(t.link.rate, Rate::Hbr);
    assert_eq!(t.attempts, 7);
    assert!(!t.link.fec);
    clean(&s, &mut c);
}
#[test]
fn lost_clock_and_maximum_swing_recover_with_patterns_disabled() {
    let (s, mut c) = world_with(
        &config(),
        ModelConfig {
            swing: 3,
            pre: 0,
            ..ModelConfig::default()
        },
    );
    s.with_device(|m, _| m.inject(F::LoseClock));
    bring_up(&s, &mut c);
    s.run(c.probe(&s)).unwrap();
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Fault::Training.into())
    );
    assert_eq!(c.state(), State::Aux);
    s.with_device(|m, _| {
        assert_eq!(m.get(r::PCS) & 0x71, 0);
        assert_eq!(m.sink().get(d::TRAINING_PATTERN_SET), 0);
        m.clear();
    });
    s.run(c.train_at(&s, &mut resources(&s), Rate::Rbr, Lanes::One))
        .unwrap();
    clean(&s, &mut c);
}
#[test]
fn branch_disconnect_reprobe_and_retrain() {
    let (s, mut c) = world();
    s.with_device(|m, _| {
        let sink = m.sink_mut();
        sink.write(5, &[1, 0, 2]);
        sink.set_count(0);
        sink.write(d::DOWNSTREAM_PORT_0, &[25]);
    });
    bring_up(&s, &mut c);
    let caps = s.run(c.probe(&s)).unwrap();
    assert_eq!(caps.downstream[0], 25);
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Unsupported::Empty.into())
    );
    s.with_device(|m, _| m.sink_mut().set_count(1));
    assert_eq!(s.run(c.service(&s)).unwrap().action, Action::Reprobe);
    s.run(c.probe(&s)).unwrap();
    s.run(c.train(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        m.sink_mut()
            .write(d::DEVICE_SERVICE_IRQ_VECTOR_ESI0, &[6, 7, 9]);
    });
    let event = s.run(c.service(&s)).unwrap();
    assert_eq!(event.action, Action::Stable);
    assert!(event.authentication() && event.test());
    assert_eq!((event.irq2, event.link_irq), (7, 9));
    let cleared = s.run(c.service(&s)).unwrap();
    assert_eq!((cleared.irq, cleared.irq2, cleared.link_irq), (0, 0, 0));
    s.with_device(|m, _| m.sink_mut().status([0; 6]));
    assert_eq!(s.run(c.service(&s)).unwrap().action, Action::Retrain);
    s.with_device(|m, _| m.sink_mut().set_count(5));
    assert_eq!(s.run(c.probe(&s)), Err(Fault::Topology(5).into()));
    clean(&s, &mut c);
}
#[test]
fn unsupported_native_capability_is_optional() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(F::Nak(d::FEC_CAPABILITY)));
    assert!(!s.run(c.probe(&s)).unwrap().fec);
    s.with_device(|m, _| m.sink_mut().write(2, &[3]));
    assert_eq!(
        s.run(c.probe(&s)),
        Err(Fault::Sink(dp::Error::Lanes(3)).into())
    );
    clean(&s, &mut c);
}
#[test]
fn automated_link_quality_and_checksum_requests() {
    let (s, mut c) = world();
    train(&s, &mut c);
    s.with_device(|m, _| {
        m.sink_mut().write(d::TEST_REQUEST, &[1, 10]);
        m.sink_mut().write(d::TEST_LANE_COUNT, &[2]);
    });
    assert_eq!(
        s.run(c.automated_test(&s, &mut resources(&s))),
        Ok(Test::Trained)
    );
    assert_eq!(c.trained().unwrap().link.lanes, Lanes::Two);
    let custom = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
    for quality in [
        Quality::D10_2,
        Quality::ErrorCount,
        Quality::Prbs7,
        Quality::Custom(custom),
        Quality::Cp2520,
        Quality::Normal,
    ] {
        let (code, bypass) = quality.encode();
        s.with_device(|m, _| {
            m.sink_mut().write(d::TEST_REQUEST, &[8]);
            m.sink_mut()
                .write(d::PHY_TEST_PATTERN, &[code.to_le_bytes()[0]]);
            m.sink_mut().write(d::TEST_80BIT_CUSTOM_PATTERN, &custom);
        });
        assert_eq!(
            s.run(c.automated_test(&s, &mut resources(&s))),
            Ok(Test::Pattern(quality))
        );
        s.with_device(|m, _| {
            assert_eq!(m.get(r::PCS_PATTERN) & 7, code);
            assert_eq!(m.get(r::PCS) & 1, u32::from(bypass));
            if code == 4 {
                assert_eq!(m.get(r::PCS_CUSTOM.at(2, 4)), 0x0a09);
            }
            if code == 5 {
                assert_eq!(m.get(r::PCS_EYE), 504);
            }
        });
    }
    s.with_device(|m, _| m.sink_mut().write(d::TEST_REQUEST, &[4]));
    let Test::Edid(checksum) = s.run(c.automated_test(&s, &mut resources(&s))).unwrap() else {
        panic!()
    };
    s.with_device(|m, _| {
        assert_eq!(m.sink().get(d::TEST_EDID_CHECKSUM), checksum);
        assert_eq!(m.sink().get(d::TEST_RESPONSE), 5);
        m.sink_mut().write(d::TEST_REQUEST, &[0x20]);
    });
    assert_eq!(
        s.run(c.automated_test(&s, &mut resources(&s))),
        Ok(Test::Nak)
    );
    clean(&s, &mut c);
}
#[test]
fn refused_requests_and_timeouts_unwind_in_reverse() {
    for fault in [
        F::Lock,
        F::Reset,
        F::Refuse(Request::Power(true)),
        F::Refuse(Request::Reserve(Pin::C, true)),
        F::Drop(r::SW_ENABLE.offset),
    ] {
        let (s, mut c) = world();
        s.with_device(|m, _| m.inject(fault));
        let result = s.run(c.start(&s, &mut resources(&s)));
        if fault == F::Lock {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Lock,
                    ..
                })
            ));
        } else {
            assert!(result.is_err());
        }
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| {
            assert_eq!(m.held(), (false, None));
            m.clear();
        });
        clean(&s, &mut c);
        bring_up(&s, &mut c);
        s.with_device(|m, _| m.inject(F::Refuse(Request::Power(false))));
        assert!(s.run(c.stop(&s, &mut resources(&s))).is_err());
        clean(&s, &mut c);
    }
}
#[test]
fn provider_failure_during_training_requires_shutdown() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.run(c.probe(&s)).unwrap();
    let request = Request::Drive([Drive::ZERO; 4]);
    s.with_device(|m, _| m.inject(F::Refuse(request)));
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Fault::Provider(request).into())
    );
    assert_eq!(
        s.run(c.train(&s, &mut resources(&s))),
        Err(Invalid::State.into())
    );
    clean(&s, &mut c);
}
