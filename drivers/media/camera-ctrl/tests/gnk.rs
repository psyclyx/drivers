//! S5KGNK binned single-exposure profile. Tables and clocks are synthetic.
mod common;

use camera_ctrl::{
    Chip, Fault, Invalid, Register, State, Unsupported, Width,
    sensor::{Controls, Gain, Mode},
};
use camera_ctrl_model::{
    Fault as Inject,
    sensor::{Fault as Event, at},
};
use common::{bring_up, mode, request, setup, table, target, world};
use csi2::{Lanes, Link, Phy, Raw};
use hw::time::us;
use i2c_model::PauseAfter;
use proptest::prelude::*;

const CHIP: Chip = Chip::S5kgnk;
const CTRL: u16 = 0x4000;
const PAGE: Register = Register::new(0xfcfc, Width::U16);

#[test]
fn probe_uses_the_reset_bank_without_a_write() {
    let (s, mut b, mut sensor) = world(CHIP);
    target(&mut b).load(CTRL, 0, &[8, 0xee]);
    assert_eq!(
        s.run(sensor.start(&mut b, &s)),
        Err(Fault::Identity {
            expected: 0x08ef,
            observed: 0x08ee
        }
        .into())
    );
    assert_eq!(target(&mut b).registers().writes().len(), 0);
    assert_eq!(
        target(&mut b).registers().reads(),
        &[at(CTRL, 0), at(CTRL, 1)]
    );
    assert_eq!(sensor.detected(), None);
    s.run(sensor.stop(&mut b, &s)).unwrap();
    target(&mut b).load(CTRL, 0, &[8, 0xef]);
    assert_eq!(s.run(sensor.start(&mut b, &s)), Ok(0x08ef));
    assert_eq!(target(&mut b).registers().writes().len(), 0);
}

#[test]
fn the_two_byte_stream_gate_is_reserved_only_on_the_operating_page() {
    let (s, mut b, mut sensor) = world(CHIP);
    s.run(sensor.start(&mut b, &s)).unwrap();
    let word = Register::new(0x100, Width::U16);
    for invalid in [
        word.set(1),
        word.set(0x100),
        Register::new(0x101, Width::U8).set(2),
        Register::new(0x100, Width::U8).set(0),
        Register::new(0xff, Width::U24).set(1),
        Register::new(0xfcfd, Width::U8).set(0),
    ] {
        assert_eq!(
            s.run(sensor.configure(&mut b, &s, setup(CHIP, &[invalid]))),
            Err(Invalid::Script(0).into())
        );
    }
    assert_eq!(target(&mut b).registers().writes().len(), 0);
    let mut list = table(CHIP);
    list.extend([word.set(0), PAGE.set(0x2018), word.set(0x100)]);
    s.run(sensor.configure(&mut b, &s, setup(CHIP, &list)))
        .unwrap();
    assert!(!target(&mut b).streaming());
    assert_eq!(target(&mut b).registers().byte(at(0x2018, 0x100)), 1);
    assert_eq!(
        s.run(sensor.frame_count(&mut b, &s)),
        Err(Unsupported::Control.into())
    );
    let enable = target(&mut b).registers().writes().len();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    s.run(sensor.update(
        &mut b,
        &s,
        20,
        Controls {
            frame: 1296,
            exposure: 1280,
            gain: Gain {
                analog: 32768,
                digital: 1024,
            },
        },
    ))
    .unwrap();
    let f = target(&mut b).frame().unwrap();
    assert_eq!((f.lines, f.coarse, f.analog), (1296, 1280, 1024));
    s.run(sensor.stop(&mut b, &s)).unwrap();
    let model = target(&mut b);
    assert!(!model.streaming());
    assert_eq!(model.violation(), None);
    // Wire bytes, including exact shrink order, no hold or digital gain.
    assert_eq!(
        &model.registers().writes()[enable..],
        &[
            (0xfcfc, 0x40),
            (0xfcfd, 0),
            (at(CTRL, 0x100), 1),
            (at(CTRL, 0x101), 0),
            (at(CTRL, 0x202), 5),
            (at(CTRL, 0x203), 0),
            (at(CTRL, 0x340), 5),
            (at(CTRL, 0x341), 16),
            (at(CTRL, 0x204), 4),
            (at(CTRL, 0x205), 0),
            (0xfcfc, 0x40),
            (0xfcfd, 0),
            (at(CTRL, 0x100), 0),
            (at(CTRL, 0x101), 0),
        ]
    );
}

#[test]
fn limits_cover_the_documented_binned_path_only() {
    let mut m = mode(CHIP);
    m.width = 4032;
    m.height = 3024;
    m.minimum_frame = 3456;
    m.line_clocks = 4740;
    m.validate(CHIP).unwrap();
    let c = Controls {
        frame: u16::MAX,
        exposure: u16::MAX - 16,
        gain: Gain::UNITY,
    };
    let program = c.program(CHIP, m, None).unwrap();
    assert_eq!(program.commands().len(), 3);
    assert!(program.frame(1).hold.is_none());
    assert_eq!(program.codes().analog, 32);
    assert_eq!(program.codes().digital, 0);
    for exposure in [0, 3, u16::MAX - 15] {
        assert!(matches!(
            Controls { exposure, ..c }.program(CHIP, m, None),
            Err(camera_ctrl::Error::Invalid(Invalid::Exposure))
        ));
    }
    assert_eq!(
        Gain {
            digital: 1025,
            ..Gain::UNITY
        }
        .encode(CHIP),
        Err(Invalid::Gain.into())
    );
    assert_eq!(
        Gain {
            analog: 32769,
            ..Gain::UNITY
        }
        .encode(CHIP),
        Err(Invalid::Gain.into())
    );
    for invalid in [
        Mode { width: 4036, ..m },
        Mode { height: 3025, ..m },
        Mode {
            depth: Raw::Bits12,
            ..m
        },
        Mode {
            link: Link::new(Lanes::new(Phy::Dphy, &[0, 1, 2, 3]).unwrap(), 920_000_000).unwrap(),
            ..m
        },
        Mode {
            link: Link::new(Lanes::new(Phy::Cphy, &[0, 1]).unwrap(), 920_000_000).unwrap(),
            ..m
        },
    ] {
        assert_eq!(invalid.validate(CHIP), Err(Invalid::Mode.into()));
    }
}

#[test]
fn interrupted_enable_and_release_can_be_recovered() {
    for enabling in [true, false] {
        for pause in 1..=2 {
            let (s, mut b, mut sensor) = bring_up(CHIP);
            if !enabling {
                s.run(sensor.stream_on(&mut b, &s)).unwrap();
            }
            let mut paused = PauseAfter::new(b, pause);
            if enabling {
                assert!(
                    s.run_within(us(10), sensor.stream_on(&mut paused, &s))
                        .is_none()
                );
            } else {
                assert!(
                    s.run_within(us(10), sensor.stream_off(&mut paused, &s))
                        .is_none()
                );
            }
            assert_eq!(sensor.state(), State::Applying);
            let mut b = paused.into_inner();
            assert_eq!(
                target(&mut b).streaming(),
                if pause == 2 { enabling } else { !enabling }
            );
            s.run(sensor.stop(&mut b, &s)).unwrap();
            assert!(!target(&mut b).streaming());
            assert_eq!(target(&mut b).violation(), None);
            assert_eq!(sensor.state(), State::Stopped);
        }
    }
}

#[test]
fn any_nack_in_a_stream_transaction_requires_recovery() {
    for enabling in [false, true] {
        for byte in 0..4 {
            let (s, mut b, mut sensor) = bring_up(CHIP);
            if !enabling {
                s.run(sensor.stream_on(&mut b, &s)).unwrap();
            }
            target(&mut b).inject(Event::Bus(Inject::RejectAfter(byte)));
            if enabling {
                assert!(s.run(sensor.stream_on(&mut b, &s)).is_err());
            } else {
                assert!(s.run(sensor.stream_off(&mut b, &s)).is_err());
            }
            assert_eq!(sensor.state(), State::Failed);
            s.run(sensor.stop(&mut b, &s)).unwrap();
            assert!(!target(&mut b).streaming());
            assert_eq!(target(&mut b).violation(), None);
        }
    }
}

proptest! {
    #[test]
    fn timing_updates_keep_the_gap_after_each_word(
        a in 1280u16..=65535, z in 1280u16..=65535, gain in 1024u32..=32768,
    ){
        let (s, mut b, mut sensor) = bring_up(CHIP);
        s.run(sensor.stream_on(&mut b, &s)).unwrap();
        for (id,frame) in [(1,a), (2,z)] {
            let mut c = request();
            c.frame = frame;
            c.exposure = frame - 16;
            c.gain.analog = gain;
            s.run(sensor.update(&mut b, &s, id, c)).unwrap();
            let f = target(&mut b).frame().unwrap();
            prop_assert_eq!((f.lines, f.coarse), (frame, frame - 16));
            prop_assert_eq!(u32::from(f.analog), gain / 32);
            prop_assert_eq!(target(&mut b).violation(), None);
        }
        s.run(sensor.stop(&mut b, &s)).unwrap();
    }
}
