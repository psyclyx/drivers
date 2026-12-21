//! AoC serial backend geometry and clock planning.
mod common;
use aoc_audio::{
    Error, Invalid, Sample,
    serial::{Backend, Base, Clock, Pll, Port, Protocol, Slots},
};
use common::FORMAT;
use proptest::prelude::*;
use serial_audio::Timing;

const PLAYBACK: Backend<'_> = Backend {
    rate_hz: 48_000,
    width: 16,
    slots: &[0, 1],
};
const PORT: Port = Port {
    protocol: Protocol::I2s,
    provider: true,
    invert_bit: false,
    invert_frame: false,
};

#[test]
fn stereo_and_container_width() {
    let mut format = FORMAT;
    for (sample, width) in [
        (Sample::I16, 16),
        (Sample::I24, 32),
        (Sample::I32, 32),
        (Sample::F32, 32),
    ] {
        format.sample = sample;
        let pcm = Backend::pcm(format, &[1, 0]).unwrap();
        let ep = PORT.endpoint(Some(pcm), None).unwrap();
        assert_eq!(ep.frame.timing(), Timing::I2S);
        assert_eq!(ep.frame.bclk(), 48_000 * 2 * width);
        assert_eq!((ep.tx, ep.rx), (3, 0));
    }
    assert!(Backend::pcm(format, &[1]).is_err());
    format.sample = Sample::I8;
    assert!(Backend::pcm(format, &[1, 0]).is_err());
    let packed = Backend {
        width: 24,
        ..PLAYBACK
    };
    assert_eq!(
        PORT.endpoint(None, Some(packed)).unwrap().frame.bclk(),
        2_304_000
    );
}
#[test]
fn physical_clock_direction() {
    let frame = PORT.endpoint(Some(PLAYBACK), None).unwrap().frame;
    let mut clock = Clock {
        base: Base::Frame,
        input: 256,
        output: 512,
    };
    assert_eq!(clock.codec(frame), Ok(12_288_000));
    assert_eq!(clock.cpu(frame), Ok(24_576_000));
    clock = Clock {
        base: Base::Bit,
        input: 1,
        output: 8,
    };
    assert_eq!(
        clock.pll(frame).unwrap(),
        Pll {
            input: 1_536_000,
            output: 12_288_000
        }
    );
    clock.base = Base::Fixed(12_000_000);
    assert_eq!(
        clock.pll(frame).unwrap(),
        Pll {
            input: 12_000_000,
            output: 96_000_000
        }
    );
    clock.input = 0;
    assert_eq!(clock.pll(frame), Err(Error::Invalid(Invalid::Clock)));
    assert_eq!(clock.cpu(frame), Ok(96_000_000));
}
#[test]
fn duplex_requires_shared_pins() {
    let port = Port {
        protocol: Protocol::DspB(Slots {
            count: 8,
            width: 32,
        }),
        invert_frame: true,
        ..PORT
    };
    let capture = Backend {
        width: 24,
        slots: &[0, 7, 2, 5],
        ..PLAYBACK
    };
    let ep = port.endpoint(Some(PLAYBACK), Some(capture)).unwrap();
    assert_eq!(
        (ep.frame.timing(), ep.tx, ep.rx),
        (Timing::DSP_B.polarity(false, true), 3, 0xa5)
    );
    let mut mismatch = capture;
    mismatch.rate_hz = 44_100;
    assert!(port.endpoint(Some(PLAYBACK), Some(mismatch)).is_err());
    assert!(
        PORT.endpoint(
            Some(PLAYBACK),
            Some(Backend {
                width: 24,
                ..PLAYBACK
            })
        )
        .is_err()
    );
    assert!(port.endpoint(None, None).is_err());
    for slots in [&[][..], &[1, 2, 1], &[8], &[1, 2, 3, 4, 5, 6, 7, 8, 9]] {
        assert!(
            port.endpoint(Some(Backend { slots, ..PLAYBACK }), None)
                .is_err()
        );
    }
}
#[test]
fn channel_and_width_limits() {
    let pcm = Backend {
        rate_hz: 11_025,
        width: 24,
        slots: &[3],
    };
    for (count, width) in [(0, 32), (9, 32), (4, 20), (2, 24), (4, 16)] {
        let port = Port {
            protocol: Protocol::DspA(Slots { count, width }),
            ..PORT
        };
        assert!(port.endpoint(Some(pcm), None).is_err());
    }
    let port = Port {
        protocol: Protocol::DspA(Slots {
            count: 4,
            width: 24,
        }),
        ..PORT
    };
    assert_eq!(
        port.endpoint(Some(pcm), None).unwrap().frame.bclk(),
        1_058_400
    );
    assert!(PORT.endpoint(Some(pcm), None).is_err());
}
proptest! {
#[test]
fn fixed_multiplier(hz in any::<u32>(),mul in any::<u32>()){
let frame=PORT.endpoint(Some(PLAYBACK),None).unwrap().frame;
let clock=Clock{base:Base::Fixed(hz),input:mul,output:1};
let expected=u32::try_from(u64::from(hz)*u64::from(mul)).ok().filter(|v|*v!=0);
prop_assert_eq!(clock.codec(frame).ok(),expected);
}
}
