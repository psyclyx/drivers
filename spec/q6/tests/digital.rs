//! Display, S/PDIF, AV timer and module registration wire vectors.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Parameter, Parameters, Reply, Service,
    afe::{
        self, Adjust, Config, Data, Display, EventKind, Extra, Interface, Media, ModuleEvent,
        Options, Port, Report, Subscription, Timing, spdif,
    },
    avcs::Build,
};
use spdif::{Channel, Dialect, Input, Mode, Setup, Status, Update};
const MEDIA: Media = Media {
    rate: 48_000,
    bits: 24,
    channels: 2,
    data: Data::Pcm,
};
fn port(id: u16) -> Port {
    Port::new(id).unwrap()
}
fn parameter(layout: Layout, b: &[u8]) -> Parameter<'_> {
    let offset = if layout == Layout::Legacy { 16 } else { 20 };
    let (p, left) = Parameter::parse(layout, &b[offset..]).unwrap();
    assert_eq!(left.len(), 0);
    p
}

#[test]
fn spdif_output_two_stage_configuration() {
    for layout in [Layout::Legacy, Layout::Instances] {
        let bits = core::array::from_fn(|i| i as u8);
        for status in [
            Status::linux(bits),
            Status {
                channel: Channel::B,
                bits,
                mask: [0xff; 24],
                dialect: Dialect::Standard,
            },
        ] {
            let port = port(0x5002);
            let setup = Setup {
                port,
                layout,
                media: MEDIA,
                mode: Mode::Output(&status),
            };
            assert_eq!(setup.clock(), Ok(6_144_000));
            let (c, b) = encode(&setup);
            assert_eq!(c.service, Service::Afe);
            let p = parameter(layout, &b);
            assert_eq!(p.id.parameter, 0x0001_0244);
            assert_eq!(p.data.len(), 76);
            let mut expected = words(&[2, 48_000, 0x0002_0000, 24, 0]);
            let (minor, kind, id) = match status.dialect {
                Dialect::Downstream => {
                    assert_eq!(&status.mask[..4], &[4, 0, 0, 0]);
                    (0, 1, 0x0001_0246)
                }
                Dialect::Standard => (1, 2, 0x0001_0245),
            };
            expected.extend(words(&[minor, kind]));
            expected.extend(bits);
            expected.extend(status.mask);
            assert_eq!(p.data, expected);
            let (_, u) = encode(&Update {
                port,
                layout,
                status: &status,
            });
            let extra = parameter(layout, &u);
            assert_eq!(extra.id.parameter, id);
            assert_eq!(extra.data, &p.data[20..]);
        }
    }
}

#[test]
fn spdif_input_has_no_status() {
    let layout = Layout::Instances;
    for (source, input) in [
        Input::Optical,
        Input::ExternalArc,
        Input::Coaxial,
        Input::VideoArc,
    ]
    .into_iter()
    .enumerate()
    {
        let port = port(0x5001);
        let setup = Setup {
            port,
            layout,
            media: Media {
                data: Data::NonLinear,
                ..MEDIA
            },
            mode: Mode::Input(input),
        };
        let (_, b) = encode(&setup);
        let p = parameter(layout, &b);
        assert_eq!(
            &p.data[..20],
            words(&[2, 48_000, 0x0002_0001, 24, source as u32])
        );
        assert_eq!(&p.data[20..], &[0; 56]);
        let short = Config::linux(port, layout, setup.media, Interface::Spdif(source as u32));
        assert_eq!(parameter(layout, &encode(&short).1).data, &p.data[..20]);
        assert_eq!(
            Update {
                port,
                layout,
                status: &Status::linux([0; 24])
            }
            .encode(&mut [0; 200]),
            Err(Error::Port)
        );
    }
}

#[test]
fn spdif_invalid_timing_or_source() {
    let layout = Layout::Legacy;
    let setup = Setup {
        port: port(0x5003),
        layout,
        media: MEDIA,
        mode: Mode::Input(Input::Optical),
    };
    for media in [
        Media { bits: 32, ..MEDIA },
        Media {
            channels: 0,
            ..MEDIA
        },
        Media {
            channels: 3,
            ..MEDIA
        },
        Media {
            channels: 1,
            data: Data::NonLinear,
            ..MEDIA
        },
        Media {
            rate: 22_050,
            ..MEDIA
        },
        Media {
            data: Data::Compressed,
            ..MEDIA
        },
    ] {
        assert_eq!(Setup { media, ..setup }.clock(), Err(Error::Format));
    }
    for id in [0x1001, 0x5000] {
        assert_eq!(
            Setup {
                port: port(id),
                ..setup
            }
            .clock(),
            Err(Error::Port)
        );
    }
    let mut b = [0; 512];
    for (id, source) in [(0x5000, 1), (0x5003, 4)] {
        assert!(
            Config::linux(port(id), layout, MEDIA, Interface::Spdif(source))
                .encode(&mut b)
                .is_err()
        );
    }
    let opts = |value| Options {
        port: port(0x5002),
        layout,
        value,
    };
    for extra in [
        Extra::Status(3, &[0; 24], &[0; 24]),
        Extra::SpdifClock(0, 2),
        Extra::SpdifClock(48_000, 3),
    ] {
        assert_eq!(opts(extra).encode(&mut b), Err(Error::Field));
    }
    for hz in [0, setup.clock().unwrap()] {
        let (_, b) = encode(&opts(Extra::SpdifClock(hz, 4)));
        assert_eq!(parameter(layout, &b).data, words(&[1, hz, 4]));
    }
}

#[test]
fn format_registration_and_dc_versions() {
    assert_eq!(EventKind::speaker(8), EventKind::SpeakerV2);
    assert_eq!(EventKind::speaker(9), EventKind::SpeakerV4);
    for (kind, id, module, event, route) in [
        (EventKind::Spdif, 0x5003, 0x0001_0251, 0x0001_010e, 1),
        (EventKind::SpeakerV2, 0xb005, 0x0001_026f, 0x0001_010d, 0),
        (EventKind::SpeakerV4, 0xb005, 0x0001_02d3, 0x0001_010d, 0),
    ] {
        for enable in [true, false] {
            let (c, b) = encode(&Subscription {
                port: port(id),
                kind,
                enable,
            });
            assert_eq!(
                (c.source, c.destination, c.reply, c.opcode),
                (route, route, Reply::Basic, 0x0001_00fd)
            );
            assert_eq!(
                b,
                words(&[1, u32::from(id), 1, module, 0, event, u32::from(enable)])
            );
        }
        assert_eq!(kind.check(port(0x5000)), Err(Error::Port));
        assert_eq!(
            kind.check(port(if route == 1 { 0xb005 } else { 0x5001 })),
            Err(Error::Port)
        );
    }
}

fn report(id: u32, kind: EventKind, data: &[u32]) -> Vec<u8> {
    let key = kind.id();
    let mut b = words(&[1, id, key.module, 0, key.parameter, (4 * data.len()) as u32]);
    b.extend(words(data));
    b
}
#[test]
fn measured_signal_and_preemphasis() {
    let b = report(
        0x5001,
        EventKind::Spdif,
        &[1, 1, 96_000, 0xab28_0001, 0x8765_4321],
    );
    let e = ModuleEvent::parse(&b).unwrap();
    assert_eq!(e.port, port(0x5001));
    let Report::Spdif(s) = e.report else { panic!() };
    assert_eq!(s.state, spdif::State::Active);
    assert_eq!(s.data, Data::NonLinear);
    assert_eq!(s.status, [0x28, 0xab, 0x21, 0x43, 0x65, 0x87]);
    assert_eq!(s.pre_emphasis(), 5);
    for i in 0..b.len() {
        assert!(ModuleEvent::parse(&b[..i]).is_err());
    }
    for (offset, v, reason) in [
        (0, 2, Error::Version),
        (4, 0x5000, Error::Port),
        (4, 0x0001_5001, Error::Port),
        (8, 0, Error::Opcode),
        (12, 1, Error::Field),
        (16, 0, Error::Opcode),
        (20, 0, Error::Length),
        (24, 0, Error::Version),
        (28, 3, Error::Field),
        (32, 0, Error::Format),
        (36, 2, Error::Format),
    ] {
        let mut bad = b.clone();
        bad[offset..offset + 4].copy_from_slice(&u32::to_le_bytes(v));
        assert_eq!(ModuleEvent::parse(&bad), Err(reason));
    }
    for state in [0, 2] {
        let empty = report(0x5003, EventKind::Spdif, &[1, state, 0, 0, 0]);
        assert!(ModuleEvent::parse(&empty).is_ok());
    }
}
#[test]
fn protect_dc_has_exact_channel_flags() {
    let decode =
        |kind, flags: &[u32]| ModuleEvent::parse(&report(0xb005, kind, flags)).map(|e| e.report);
    assert_eq!(
        decode(EventKind::SpeakerV2, &[0, 1]),
        Ok(Report::Dc {
            channels: 2,
            mask: 2
        })
    );
    assert_eq!(
        decode(EventKind::SpeakerV4, &[4, 1, 0, 0, 1]),
        Ok(Report::Dc {
            channels: 4,
            mask: 9
        })
    );
    assert_eq!(decode(EventKind::SpeakerV4, &[1, 2]), Err(Error::Field));
    assert_eq!(decode(EventKind::SpeakerV2, &[0]), Err(Error::Length));
    for f in [&[][..], &[0], &[5, 0, 0, 0, 0, 0], &[1, 1, 1], &[2, 0]] {
        assert_eq!(decode(EventKind::SpeakerV4, f), Err(Error::Length));
    }
}

#[test]
fn display_indices_then_port_timing() {
    for ((allocation, present), channels) in
        [(0, 0), (2, 3), (6, 7), (10, 7), (11, 7), (18, 15), (19, 15)]
            .into_iter()
            .zip(2..)
    {
        let media = Media { channels, ..MEDIA };
        let display = Display::new(media, 2, 1).unwrap();
        assert_eq!(
            (display.allocation(), display.sample_present()),
            (allocation, present)
        );
        assert_eq!(display.media(), media);
        assert_eq!((display.controller(), display.stream()), (2, 1));
        let layout = Layout::Instances;
        for id in [0x6020, 0x100e, 0x6002] {
            let port = port(id);
            let (_, b) = encode(&Options {
                port,
                layout,
                value: display.indices(),
            });
            let mut iter = Parameters::new(layout, &b[20..]);
            for (id, value) in [(0x0001_02b5, 1), (0x0001_02b6, 2)] {
                let p = iter.next().unwrap().unwrap();
                assert_eq!(p.id.parameter, id);
                assert_eq!(p.data, words(&[1, value]));
            }
            assert!(iter.next().is_none());
            let (_, b) = encode(&display.config(port, layout).unwrap());
            let p = parameter(layout, &b);
            assert_eq!(p.id.parameter, 0x0001_0210);
            assert_eq!(
                &p.data[..16],
                words(&[1, u32::from(allocation) << 16, 48_000, 24])
            );
            assert_eq!(p.data.len(), usize::from(afe::MODE_BYTES));
            assert!(p.data[16..].iter().all(|b| *b == 0));
        }
    }
}
#[test]
fn display_custom_channel_and_endpoint_checks() {
    let d = Display::new(MEDIA, 0, 0).unwrap();
    assert_eq!(d.custom(0x29, 7).unwrap().allocation(), 0x29);
    assert_eq!(d.custom(0x33, 0), Err(Error::Channel));
    assert_eq!(d.custom(8, 16), Err(Error::Channel));
    for (ctl, stream) in [(3, 0), (1, 2)] {
        assert_eq!(Display::new(MEDIA, ctl, stream), Err(Error::Field));
    }
    for n in [1, 9] {
        assert_eq!(
            Display::new(
                Media {
                    channels: n,
                    ..MEDIA
                },
                0,
                0
            ),
            Err(Error::Channel)
        );
    }
    for media in [
        Media {
            data: Data::Dsd,
            ..MEDIA
        },
        Media {
            rate: 8000,
            ..MEDIA
        },
        Media { bits: 32, ..MEDIA },
    ] {
        assert_eq!(Display::new(media, 1, 0), Err(Error::Format));
    }
    assert!(d.config(port(0x5000), Layout::Legacy).is_err());
    assert_eq!(
        Options {
            port: port(0x6020),
            layout: Layout::Legacy,
            value: Extra::Display(2, 1)
        }
        .encode(&mut [0; 64]),
        Err(Error::Field)
    );
}

#[test]
fn av_timer_direction_restarts_and_drift() {
    let b = words(&[1, 1, 1, (-34i32).cast_unsigned(), 0x0123_4567, 0x89ab_cdef]);
    assert_eq!(
        Timing::parse(&b),
        Ok(Timing {
            direction: Direction::Capture,
            resync: true,
            drift: -34,
            timestamp: 0x89ab_cdef_0123_4567
        })
    );
    let req = Timing::request(port(0x6002), Layout::Legacy);
    assert_eq!(req.max_bytes, 24);
    assert_eq!(req.id.parameter, 0x0001_02ad);
    encode(&req);
    for i in 0..24 {
        assert_eq!(Timing::parse(&b[..i]), Err(Error::Length));
    }
    for b in [
        words(&[0, 0, 0, 0, 0, 0]),
        words(&[1, 0x0001_0000, 0, 0, 0, 0]),
        words(&[1, 2, 0, 0, 0, 0]),
        words(&[1, 0, 2, 0, 0, 0]),
    ] {
        assert!(Timing::parse(&b).is_err());
    }
}

#[test]
fn pll_adjust_and_reset() {
    let build = Build {
        major: 2,
        minor: 9,
        branch: 3,
        subbranch: 22,
    };
    assert!(Adjust::supported(build, 10));
    assert!(!Adjust::supported(build, 9));
    assert!(!Adjust::supported(Build { branch: 2, ..build }, 10));
    for layout in [Layout::Legacy, Layout::Instances] {
        let set = Adjust {
            layout,
            source: "LPAPLL0",
            correction: Some(-1),
        };
        for correction in [None, Some(-1)] {
            let (_, b) = encode(&Adjust { correction, ..set });
            let (p, rest) = Parameter::parse(layout, &b[16..]).unwrap();
            assert_eq!(rest.len(), 0);
            assert_eq!(p.id, afe::CLOCK_ADJUST);
            let mut expected = words(&[
                correction.unwrap_or(0).cast_unsigned(),
                u32::from(correction.is_none()),
            ]);
            expected.extend(b"LPAPLL0");
            expected.resize(40, 0);
            assert_eq!(p.data, expected);
        }
        for source in ["", "A\0B", "A B", "A1234567890123456789012345678901"] {
            assert_eq!(
                Adjust { source, ..set }.encode(&mut [0; 100]),
                Err(Error::Field)
            );
        }
    }
}
