//! Power paths, protection, packets and cancellation.
mod common;
use common::{GOOD, LIMITS, Pins, S, dev, run, settle, setup};
use hw::time::ms;
use i2c::{Addr, ErrorKind};
use i2c_model::{PauseAfter, SimI2c};
use nu1669::{
    Config, Controller, Error, Events, Fault, FodMode, Invalid, Limits, Message, Mode, Sample,
    State, Trip, Unsupported, Wait, wire::info,
};
use nu1669_model::{Fault as Failure, ModelConfig};

fn receiving() -> (S, SimI2c, Pins, Controller) {
    let (s, mut b, mut p, mut c) = setup(ModelConfig::default());
    run(&s, c.start(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(c.state(), State::Receiving);
    assert!(p.enabled());
    (s, b, p, c)
}
fn direct() -> (S, SimI2c, Pins, Controller) {
    let (s, mut b, mut p, mut c) = receiving();
    run(&s, c.direct(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(c.state(), State::Direct);
    assert!(dev(&mut b).direct());
    (s, b, p, c)
}
fn transmitting() -> (S, SimI2c, Pins, Controller) {
    let (s, mut b, mut p, mut c) = setup(ModelConfig::default());
    run(&s, c.transmit(&mut b, &s, &mut p.lend())).unwrap();
    settle(&s, &mut b);
    assert_eq!(c.state(), State::Transmitting);
    assert!(dev(&mut b).transmitting());
    assert!(!p.enabled());
    (s, b, p, c)
}

#[test]
fn receives_sets_output_and_uses_the_direct_path() {
    let (s, mut b, mut p, mut c) = receiving();
    run(&s, c.set_output(&mut b, &s, 15_000)).unwrap();
    // The firmware takes the write a millisecond later.
    settle(&s, &mut b);
    assert_eq!(run(&s, c.sample(&mut b, &s)).unwrap().output_mv, 15_000);
    run(&s, c.direct(&mut b, &s, &mut p.lend())).unwrap();
    run(&s, c.regulated(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(c.state(), State::Receiving);
    assert!(!dev(&mut b).direct());
    assert!(p.enabled());
    run(&s, c.direct(&mut b, &s, &mut p.lend())).unwrap();
    run(&s, c.shutdown(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(!dev(&mut b).direct());
    assert!(!p.enabled());
    assert_eq!(dev(&mut b).violations(), 0);
}

#[test]
fn rejects_unsafe_settings_and_wrong_states() {
    let bad = Limits {
        output_mv: 0,
        ..LIMITS
    };
    assert!(Controller::new(Config::new(common::ADDR, bad)).is_err());
    let never = Limits {
        junction: u16::MAX,
        ..LIMITS
    };
    assert!(Controller::new(Config::new(common::ADDR, never)).is_err());
    assert!(Controller::new(Config::new(Addr::new(0), LIMITS)).is_err());
    let (s, mut b, mut p, mut c) = setup(ModelConfig::default());
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(run(&s, c.set_output(&mut b, &s, 5000)), state);
    assert_eq!(run(&s, c.direct(&mut b, &s, &mut p.lend())), state);
    assert_eq!(run(&s, c.ping(&mut b, &s)), state);
    assert_eq!(b.transfers, 0);
    let (s, mut b, _, mut c) = receiving();
    for mv in [0, LIMITS.output_mv + 1, u16::MAX] {
        assert_eq!(
            run(&s, c.set_output(&mut b, &s, mv)),
            Err(Invalid::Output(mv).into())
        );
    }
    assert_eq!(dev(&mut b).log(), []);
}

#[test]
fn every_limit_cuts_both_the_direct_path_and_rx_enable() {
    let cases = [
        (
            Sample {
                output_mv: 20_001,
                ..GOOD
            },
            Trip::Output,
        ),
        (
            Sample {
                rectifier_mv: 22_001,
                ..GOOD
            },
            Trip::Rectifier,
        ),
        (
            Sample {
                output_ma: 2_501,
                ..GOOD
            },
            Trip::Current,
        ),
        (
            Sample {
                junction: 101,
                ..GOOD
            },
            Trip::Temperature,
        ),
        (
            Sample {
                junction: u16::MAX,
                ..GOOD
            },
            Trip::Reading,
        ),
        (
            Sample {
                output_mv: 0,
                ..GOOD
            },
            Trip::Reading,
        ),
    ];
    for (sample, trip) in cases {
        let (s, mut b, mut p, mut c) = direct();
        assert_eq!(run(&s, c.supervise(&mut b, &s, &mut p.lend())), Ok(GOOD));
        dev(&mut b).measure(sample);
        assert_eq!(
            run(&s, c.supervise(&mut b, &s, &mut p.lend())),
            Err(Fault::Tripped(trip).into())
        );
        assert_eq!(c.last_trip(), Some(trip));
        assert_eq!(c.state(), State::Failed);
        assert!(!dev(&mut b).direct());
        assert!(!p.enabled());
    }
}

#[test]
fn direct_charging_does_not_start_outside_the_limits() {
    let (s, mut b, mut p, mut c) = receiving();
    dev(&mut b).measure(Sample {
        rectifier_mv: 30_000,
        ..GOOD
    });
    assert_eq!(
        run(&s, c.direct(&mut b, &s, &mut p.lend())),
        Err(Fault::Tripped(Trip::Rectifier).into())
    );
    assert!(
        dev(&mut b)
            .log()
            .iter()
            .all(|w| w != &(info::DIRECT, vec![1]))
    );
    assert!(!p.enabled());
}

#[test]
fn every_receiver_protection_flag_cuts_power() {
    for bit in 0..32 {
        let (s, mut b, mut p, mut c) = direct();
        let flag = 1u32 << bit;
        dev(&mut b).raise(flag);
        let got = run(&s, c.service(&mut b, &s, &mut p.lend()));
        settle(&s, &mut b);
        if flag & Events::RECEIVER_FAULTS != 0 {
            assert_eq!(got, Err(Fault::Tripped(Trip::Interrupt(flag)).into()));
            assert!(!dev(&mut b).direct());
            assert!(!p.enabled());
        } else {
            assert_eq!(got.unwrap().events, Events(flag));
            assert_eq!(c.state(), State::Direct);
        }
        assert_eq!(dev(&mut b).info(info::FLAGS + bit / 8), 0, "bit {bit}");
    }
    let (s, mut b, mut p, mut c) = direct();
    dev(&mut b).raise(u32::MAX);
    assert_eq!(
        run(&s, c.service(&mut b, &s, &mut p.lend())),
        Err(Fault::Tripped(Trip::Reading).into())
    );
    assert!(!p.enabled());
}

#[test]
fn every_transmitter_fault_stops_the_coil() {
    for bit in [1, 24, 25, 26, 27, 28, 29, 30, 31] {
        let (s, mut b, mut p, mut c) = transmitting();
        run(&s, c.ping(&mut b, &s)).unwrap();
        dev(&mut b).raise(1 << bit);
        assert_eq!(
            run(&s, c.service(&mut b, &s, &mut p.lend())),
            Err(Fault::Tripped(Trip::Interrupt(1 << bit)).into())
        );
        assert!(!dev(&mut b).transmitting());
        assert_eq!(c.state(), State::Failed);
    }
}

#[test]
fn power_is_cut_when_the_chip_stops_answering() {
    let (s, mut b, mut p, mut c) = direct();
    dev(&mut b).vanish();
    assert_eq!(
        run(&s, c.supervise(&mut b, &s, &mut p.lend())),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert!(!p.enabled());
    assert_eq!(c.state(), State::Failed);
    // The transmitter has no second switch, so silence is not success.
    let (s, mut b, mut p, mut c) = transmitting();
    dev(&mut b).vanish();
    assert_eq!(
        run(&s, c.shutdown(&mut b, &s, &mut p.lend())),
        Err(Fault::Unconfirmed.into())
    );
    assert_eq!(c.state(), State::Unconfirmed);
    assert!(run(&s, c.transmit(&mut b, &s, &mut p.lend())).is_err());
    c.power_removed(&s);
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn removed_adapter_still_releases_rx_enable() {
    let (s, mut b, mut p, mut c) = direct();
    b.vanish();
    assert_eq!(
        run(&s, c.supervise(&mut b, &s, &mut p.lend())),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Gone);
    assert!(!p.enabled());
}

#[test]
fn a_failed_gpio_is_unconfirmed_even_if_the_path_opened() {
    let (s, mut b, mut p, mut c) = direct();
    p.fail = true;
    dev(&mut b).measure(Sample {
        output_ma: 9_000,
        ..GOOD
    });
    assert_eq!(
        run(&s, c.supervise(&mut b, &s, &mut p.lend())),
        Err(Fault::Unconfirmed.into())
    );
    assert_eq!(c.last_trip(), Some(Trip::Current));
    assert!(!dev(&mut b).direct());
    p.fail = false;
    run(&s, c.shutdown(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn refused_and_welded_direct_paths_end_with_power_off() {
    let (s, mut b, mut p, mut c) = receiving();
    dev(&mut b).inject(Some(Failure::Refuse));
    assert_eq!(
        run(&s, c.direct(&mut b, &s, &mut p.lend())),
        Err(Fault::Refused.into())
    );
    assert!(!p.enabled());
    let (s, mut b, mut p, mut c) = direct();
    dev(&mut b).inject(Some(Failure::Weld));
    assert_eq!(
        run(&s, c.regulated(&mut b, &s, &mut p.lend())),
        Err(Fault::Unconfirmed.into())
    );
    assert!(!p.enabled());
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn a_stuck_command_buffer_times_out_and_cuts_power() {
    let (s, mut b, mut p, mut c) = receiving();
    dev(&mut b).inject(Some(Failure::Buffer));
    run(&s, c.set_output(&mut b, &s, 9_000)).unwrap();
    let got = run(&s, c.direct(&mut b, &s, &mut p.lend()));
    assert!(
        matches!(
            got,
            Err(Error::Timeout {
                waiting_for: Wait::Buffer,
                ..
            })
        ),
        "{got:?}"
    );
    assert!(!p.enabled());
}

#[test]
fn wrong_identity_releases_rx_enable() {
    let (s, mut b, mut p, mut c) = setup(ModelConfig {
        version: None,
        ..ModelConfig::default()
    });
    assert_eq!(
        run(&s, c.start(&mut b, &s, &mut p.lend())),
        Err(Unsupported::Identity(0, 0, 0).into())
    );
    assert!(!p.enabled());
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn packets_profile_and_coefficients() {
    let (s, mut b, mut p, mut c) = receiving();
    dev(&mut b).set_info(info::PROFILE, &[0xfe, 0x31, 0x1e, 0, 0x34, 0x12]);
    let profile = run(&s, c.profile(&mut b, &s)).unwrap();
    assert_eq!((profile.mode, profile.control_error), (Mode::Extended, -2));
    assert_eq!(
        (profile.class_mw(false), profile.class_mw(true)),
        (15_000, 11_000)
    );
    assert_eq!(run(&s, c.manufacturer(&mut b, &s)), Ok(0x1234));
    dev(&mut b).set_info(info::RECEIVED, &[1, 2, 3, 4, 5, 6]);
    dev(&mut b).raise(Events::RECEIVED);
    let got = run(&s, c.service(&mut b, &s, &mut p.lend())).unwrap();
    assert_eq!(got.packet, Some([1, 2, 3, 4, 5, 6]));
    run(&s, c.send(&mut b, &s, Message::Query(0x4a))).unwrap();
    run(&s, c.send(&mut b, &s, Message::Match([7, 9]))).unwrap();
    run(&s, c.set_reference(&mut b, &s, [7, 9])).unwrap();
    run(&s, c.silence(&mut b, &s)).unwrap();
    let data: Vec<u8> = (1..=24).collect();
    run(&s, c.set_fod(&mut b, &s, FodMode::Fast, true, &data)).unwrap();
    for n in [0, 41] {
        assert_eq!(
            run(
                &s,
                c.set_fod(&mut b, &s, FodMode::Basic, false, &vec![0; n])
            ),
            Err(Invalid::Length(n).into())
        );
    }
    settle(&s, &mut b);
    let log = dev(&mut b).log();
    assert_eq!(log[1], (info::SEND, vec![0x18, 0x4a, 0xb5, 0xff, 0]));
    assert_eq!(log[2], (info::SEND, vec![0x38, 0x48, 7, 9]));
    assert_eq!(log[5], (info::COVER, vec![1]));
    assert_eq!(log[6], (info::FOD_LENGTH, vec![24]));
    assert_eq!(
        log[9],
        (info::FOD[2], vec![21, 22, 23, 24, 0, 0, 0, 0, 0, 0])
    );
    assert_eq!(log.last(), Some(&(info::FOD_LOAD, vec![3])));
}

/// Drop `direct` at every bus completion. Shutdown must always recover.
#[test]
fn cancelled_direct_start_is_recovered_by_shutdown() {
    let mut cancelled = 0;
    for nth in 1..20 {
        let (s, b, mut p, mut c) = receiving();
        let mut paused = PauseAfter::new(b, nth);
        let done = s.run_within(ms(500), c.direct(&mut paused, &s, &mut p.lend()));
        let mut b = paused.into_inner();
        if done.is_none() {
            cancelled += 1;
        }
        run(&s, c.shutdown(&mut b, &s, &mut p.lend())).unwrap();
        settle(&s, &mut b);
        assert_eq!(c.state(), State::Stopped);
        assert!(!p.enabled());
        assert!(!dev(&mut b).direct());
        assert_eq!(dev(&mut b).violations(), 0);
    }
    assert!(cancelled >= 6, "{cancelled}");
}

/// The firmware never takes the stop command, so the coil may be on.
#[test]
fn an_ignored_transmitter_stop_is_unconfirmed() {
    let (s, mut b, mut p, mut c) = transmitting();
    dev(&mut b).inject(Some(Failure::Buffer));
    assert_eq!(
        run(&s, c.shutdown(&mut b, &s, &mut p.lend())),
        Err(Fault::Unconfirmed.into())
    );
    assert!(dev(&mut b).transmitting());
    dev(&mut b).inject(None);
    c.power_removed(&s);
    assert_eq!(c.state(), State::Stopped);
}

/// Flags that cannot be cleared would hide the next protection event.
#[test]
fn a_failed_acknowledge_cuts_power() {
    let (s, mut b, mut p, mut c) = direct();
    dev(&mut b).inject(Some(Failure::Buffer));
    run(&s, c.silence(&mut b, &s)).unwrap();
    dev(&mut b).raise(Events::LDO_ON);
    let got = run(&s, c.service(&mut b, &s, &mut p.lend()));
    assert!(matches!(got, Err(Error::Timeout { .. })), "{got:?}");
    assert!(!p.enabled());
    assert_eq!(c.state(), State::Failed);
}
