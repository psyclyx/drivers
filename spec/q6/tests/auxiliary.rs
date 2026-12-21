//! Serial port, LPASS clock and PCM parameter vectors.
mod common;
use common::{encode, words};
use q6::{
    Command,
    Direction::{Capture, Playback},
    Error, Layout, Parameter,
    afe::{
        Aux, Config, Data, Interface, Media, Pcm, Port,
        spdif::{Input, Mode, Setup, Status},
    },
};

fn pins() -> Pcm {
    Pcm {
        aux: true,
        internal: true,
        frame: 4,
        quantization: 2,
        drive: true,
        slots: [4, 0, 0, 0],
    }
}
fn media() -> Media {
    Media {
        rate: 16_000,
        channels: 1,
        bits: 16,
        data: Data::Pcm,
    }
}
#[test]
fn paired_afe_ports_share_clocks_with_eight_tdm_streams() {
    for (aux, rx, tdm, clock) in [
        (Aux::Primary, 0x100a, 0x9000, 0x200),
        (Aux::Secondary, 0x100c, 0x9010, 0x202),
        (Aux::Tertiary, 0x1012, 0x9020, 0x204),
        (Aux::Quaternary, 0x1014, 0x9030, 0x206),
        (Aux::Quinary, 0x103c, 0x9040, 0x208),
        (Aux::Senary, 0x103e, 0x9050, 0x20b),
    ] {
        for ext in [true, false] {
            let id = clock + u32::from(ext);
            for (dir, p) in [(Playback, rx), (Capture, rx + 1)] {
                let port = aux.port(dir);
                assert_eq!(port.id(), p);
                assert_eq!(port.aux(), Some(aux));
                assert_eq!(port.serial_clock(ext), Some(id));
            }
            for j in 0..16 {
                let port = Port::new(tdm + j).unwrap();
                assert_eq!(port.serial_clock(ext), Some(id));
                assert_eq!(port.aux(), None);
            }
        }
    }
}
#[test]
fn bit_clock_namespace() {
    for (port, clock) in [
        (0x1000, 0x100),
        (0x1007, 0x106),
        (0x1010, 0x102),
        (0x1016, 0x10b),
        (0x1019, 0x10d),
        (0x906e, 0x20d),
        (0x9070, 0x20f),
        (0x9089, 0x211),
        (0x909f, 0x213),
    ] {
        let p = Port::new(port).unwrap();
        assert_eq!(p.serial_clock(false), Some(clock));
        assert_eq!(p.serial_clock(true), Some(clock + 1));
    }
    for n in 0..14 {
        let p = Port::new(0x102e + n).unwrap();
        assert_eq!(p.serial_clock(false), Some(0x10f + u32::from(n / 2)));
        assert_eq!(p.serial_clock(true), None);
    }
    assert_eq!(Port::new(0x5001).unwrap().serial_clock(false), None);
}
#[test]
fn mono_and_four_channel_pcm_wire_format() {
    let stereo = Pcm {
        slots: [1, 4, 0, 0],
        ..pins()
    };
    for (p, n, mask) in [
        (pins(), 1, 8),
        (stereo, 2, 9),
        (
            Pcm {
                slots: [4, 3, 2, 1],
                ..pins()
            },
            4,
            15,
        ),
    ] {
        for rate in [8000, 16_000] {
            let m = Media {
                rate,
                channels: n,
                ..media()
            };
            assert_eq!(p.frame_bits(), Ok(128));
            assert_eq!(p.check(m), Ok(mask));
            assert_eq!(p.linux(rate).is_ok(), n == 1);
            let cfg = Config::linux(
                Aux::Tertiary.port(Capture),
                Layout::Instances,
                m,
                Interface::Aux(p),
            );
            let (_, b) = encode(&cfg);
            let (param, rest) = Parameter::parse(Layout::Instances, &b[20..]).unwrap();
            assert_eq!(rest.len(), 0);
            assert_eq!(param.id.parameter, 0x0001_020e);
            let mut expected = words(&[
                1,
                0x0001_0001,
                0x0002_0004,
                1,
                rate,
                16 | (u32::from(n) << 16),
            ]);
            for slot in p.slots {
                expected.extend(slot.to_le_bytes());
            }
            assert_eq!(&param.data[..32], expected);
            assert!(param.data[32..].iter().all(|b| *b == 0));
        }
    }
}
#[test]
fn wired_channels_and_quantization() {
    let cfg = Config::linux(
        Aux::Primary.port(Playback),
        Layout::Legacy,
        media(),
        Interface::Aux(pins()),
    );
    for m in [
        Media {
            rate: 32_000,
            ..media()
        },
        Media {
            bits: 24,
            ..media()
        },
        Media {
            channels: 5,
            ..media()
        },
        Media {
            channels: 0,
            ..media()
        },
        Media {
            data: Data::NonLinear,
            ..media()
        },
    ] {
        assert!(Config { media: m, ..cfg }.encode(&mut [0; 512]).is_err());
    }
    for p in [
        Pcm { frame: 6, ..pins() },
        Pcm {
            quantization: 6,
            ..pins()
        },
        Pcm {
            slots: [0; 4],
            ..pins()
        },
        Pcm {
            slots: [17, 0, 0, 0],
            ..pins()
        },
        Pcm {
            slots: [1, 1, 0, 0],
            ..pins()
        },
    ] {
        assert!(
            Config {
                interface: Interface::Aux(p),
                ..cfg
            }
            .encode(&mut [0; 512])
            .is_err()
        );
    }
    let dup = Pcm {
        slots: [1, 1, 0, 0],
        ..pins()
    };
    assert_eq!(
        dup.check(Media {
            channels: 2,
            ..media()
        }),
        Err(Error::Channel)
    );
    let compact = Pcm {
        frame: 0,
        quantization: 1,
        slots: [1, 0, 0, 0],
        ..pins()
    };
    assert_eq!(compact.check(media()), Ok(1));
    assert_eq!(compact.linux(8000), Err(Error::Channel));
    assert_eq!(
        Pcm {
            quantization: 2,
            ..compact
        }
        .check(media()),
        Err(Error::Format)
    );
    let last = Pcm {
        frame: 5,
        slots: [32, 0, 0, 0],
        ..compact
    };
    assert_eq!(last.check(media()), Ok(1 << 31));
    assert!(last.linux(16_000).is_err());
}
#[test]
fn spdif_core_and_npl() {
    for id in 0x5000..=0x5003 {
        let port = Port::new(id).unwrap();
        let status = Status::linux([0; 24]);
        let output = port.direction() == Playback;
        let mode = if output {
            Mode::Output(&status)
        } else {
            Mode::Input(Input::ExternalArc)
        };
        let setup = Setup {
            port,
            mode,
            layout: Layout::Legacy,
            media: Media {
                rate: 44_100,
                channels: 2,
                ..media()
            },
        };
        let (core, extra) = setup.clocks((!output).then_some(120_000_000)).unwrap();
        let block = u32::from((id - 0x5000) / 2);
        if output {
            assert_eq!((core.id, core.hz), (0x500 + block, 44_100 * 128));
            let npl = extra.unwrap();
            assert_eq!((npl.id, npl.hz), (0x504 + block, core.hz));
        } else {
            assert_eq!((core.id, core.hz), (0x502 + block, 120_000_000));
            assert!(extra.is_none());
        }
        assert_eq!(setup.clocks(Some(0)), Err(Error::Field));
        assert!(setup.clocks(output.then_some(1)).is_err());
    }
}
