//! Optional IMX858 V4L2 RAW10 control ABI.
mod common;
use camera_ctrl::{
    Chip, Invalid, Register, State, Unsupported, Width,
    sensor::{Controls, Exposure, Gain, Mode},
};
use camera_ctrl_model::{Fault as ByteFault, sensor::Fault};
use common::{bring_up, mode, request, setup, target, world};
use csi2::{Lanes, Link, Phy, Raw};
use proptest::prelude::*;

const LINEAR: Chip = Chip::Imx858Linear;
#[test]
fn same_id_requires_explicit_profile_selection() {
    let (s, mut b, mut sensor) = world(LINEAR);
    assert_eq!(Chip::Imx858.identity(), LINEAR.identity());
    assert_eq!(s.run(sensor.start(&mut b, &s)), Ok(0x858));
    assert_eq!(target(&mut b).registers().reads(), &[0x16, 0x17]);
    assert_eq!(Gain::minimum(LINEAR), Gain::UNITY);
    assert_eq!(Gain::UNITY.encode(Chip::Imx858), Err(Invalid::Gain.into()));
    assert!(
        Gain {
            analog: 16385,
            ..Gain::UNITY
        }
        .encode(Chip::Imx858)
        .is_ok()
    );
    for bad in [
        Gain {
            analog: 16385,
            ..Gain::UNITY
        },
        Gain {
            digital: 1025,
            ..Gain::UNITY
        },
    ] {
        assert_eq!(bad.encode(LINEAR), Err(Invalid::Gain.into()));
    }
    let long = Exposure::Long {
        lines: 1024,
        gain: Gain::UNITY,
    };
    assert!(matches!(
        long.program(LINEAR, mode(LINEAR), None),
        Err(camera_ctrl::Error::Unsupported(Unsupported::Control))
    ));
    for reg in [0x0100, 0x0104, 0x3160, 0x3010, 0x3056, 0x3190] {
        let table = [Register::new(reg - 1, Width::U16).set(1)];
        let err = if reg == 0x3190 {
            Invalid::Mode
        } else {
            Invalid::Script(0)
        };
        assert_eq!(
            s.run(sensor.configure(&mut b, &s, setup(LINEAR, &table))),
            Err(err.into())
        );
    }
    assert_eq!(target(&mut b).registers().writes().len(), 0);
}

#[test]
fn raw10_three_trios_and_full_frame_register() {
    let mut m = mode(LINEAR);
    m.width = 3840;
    m.height = 2736;
    m.minimum_frame = 4200;
    let controls = Controls {
        frame: u16::MAX,
        exposure: u16::MAX - 48,
        gain: Gain::from_sony_code(LINEAR, 960).unwrap(),
    };
    let p = controls.program(LINEAR, m, None).unwrap();
    assert_eq!(p.commands().len(), 3);
    assert_eq!(p.codes().analog, 960);
    assert_eq!(p.codes().digital, 0);
    assert!(p.frame(1).hold.is_none());
    for exposure in [0, 3, u16::MAX - 47] {
        assert!(matches!(
            Controls {
                exposure,
                ..controls
            }
            .program(LINEAR, m, None),
            Err(camera_ctrl::Error::Invalid(Invalid::Exposure))
        ));
    }
    for bad in [
        Mode {
            depth: Raw::Bits12,
            ..m
        },
        Mode { width: 3844, ..m },
        Mode { height: 2737, ..m },
        Mode {
            link: Link::new(Lanes::new(Phy::Dphy, &[0, 1, 2, 3]).unwrap(), 800_000_000).unwrap(),
            ..m
        },
        Mode {
            link: Link::new(Lanes::new(Phy::Cphy, &[0, 1]).unwrap(), 800_000_000).unwrap(),
            ..m
        },
    ] {
        assert_eq!(bad.validate(LINEAR), Err(Invalid::Mode.into()));
    }
}

#[test]
fn every_native_code_round_trips() {
    for chip in [Chip::Imx471, Chip::Imx858, LINEAR] {
        let range = if chip == Chip::Imx858 {
            512..=1023
        } else {
            0..=960
        };
        for code in (0..=1024).chain([u16::MAX]) {
            let gain = Gain::from_sony_code(chip, code);
            assert_eq!(gain.is_ok(), range.contains(&code), "{chip:?} {code}");
            if let Ok(gain) = gain {
                let c = gain.encode(chip).unwrap();
                assert_eq!(c.analog, code);
                assert_eq!(c.digital, if chip == LINEAR { 0 } else { 256 });
            }
        }
    }
    assert_eq!(
        Gain::from_sony_code(Chip::S5kgnk, 16),
        Err(Unsupported::Control.into())
    );
}

#[test]
fn only_three_words_change_between_stream_gates() {
    let (s, mut b, mut sensor) = bring_up(LINEAR);
    let base = target(&mut b).registers().writes().len();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    let next = Controls {
        frame: 1281,
        exposure: 1233,
        gain: Gain::from_sony_code(LINEAR, 659).unwrap(),
    };
    s.run(sensor.update(&mut b, &s, 1, next)).unwrap();
    let f = target(&mut b).frame().unwrap();
    assert_eq!(
        (f.lines, f.coarse, f.analog, f.digital),
        (1281, 1233, 659, 0)
    );
    s.run(sensor.stop(&mut b, &s)).unwrap();
    let dev = target(&mut b);
    assert_eq!(
        &dev.registers().writes()[base..],
        &[
            (0x100, 1),
            (0x202, 4),
            (0x203, 0xd1),
            (0x340, 5),
            (0x341, 1),
            (0x204, 2),
            (0x205, 0x93),
            (0x100, 0)
        ]
    );
    assert_eq!(dev.violation(), None);
}

#[test]
fn partial_frame_preserves_the_last_confirmed_controls() {
    for byte in 0..6 {
        let (s, mut b, mut sensor) = bring_up(LINEAR);
        s.run(sensor.stream_on(&mut b, &s)).unwrap();
        target(&mut b).inject(Fault::Bus(ByteFault::RejectAfter(byte)));
        let next = Controls {
            frame: 1280,
            exposure: 1000,
            gain: Gain::UNITY,
        };
        assert!(s.run(sensor.update(&mut b, &s, 1, next)).is_err());
        assert_eq!(sensor.controls(), Some(request()));
        assert_eq!(sensor.state(), State::Failed);
        s.run(sensor.stop(&mut b, &s)).unwrap();
        assert!(!target(&mut b).streaming());
        assert!(!target(&mut b).held());
    }
}

proptest! {
  #[test]
  fn maximum_integration_never_overlaps_the_next_update(
    before in 1280u16..=65535, after in 1280u16..=65535, code in 0u16..=960
  ){
    let (s,mut b,mut sensor)=bring_up(LINEAR);
    s.run(sensor.stream_on(&mut b,&s)).unwrap();
    for (id,frame) in [(1,before),(2,after)] {
        let controls=Controls{frame,exposure:frame-48,gain:Gain::from_sony_code(LINEAR,code).unwrap()};
        s.run(sensor.update(&mut b,&s,id,controls)).unwrap();
        let f=target(&mut b).frame().unwrap();
        prop_assert_eq!((f.lines,f.coarse,f.analog),(frame,frame-48,code));
        prop_assert_eq!(target(&mut b).violation(),None);
    }
    s.run(sensor.stop(&mut b,&s)).unwrap();
  }
}
