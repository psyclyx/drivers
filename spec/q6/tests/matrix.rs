//! Matrix timing, decoder constraints and sidetone calibration.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Parameter, Reply, Service,
    afe::{Extra, Iir, LOOPBACK_CONFIG, LOOPBACK_GAIN, Options, Port, SIDETONE_FILTER},
    asm::{
        Bridge, Link, Stream, codec,
        sync::{Clock, Control, Read, Setting},
    },
    pcm::Version,
};

fn id() -> Stream {
    Stream::new(5, 3).unwrap()
}

#[test]
fn decoder_endpoints() {
    let link = Link {
        stream: id(),
        bridge: Bridge::pcm(false),
        topology: 99,
        bits: 32,
    };
    assert_eq!(encode(&link).0.opcode, 0x0001_0d8e);
    let low = Link {
        bridge: Bridge::pcm(true),
        ..link
    };
    assert_eq!(
        encode(&low).1,
        words(&[1 << 28, 0x0001_0da5, 0x0001_0da5, 99, 0, 32])
    );
    for input in [Version::V3.id(), codec::AC3, codec::EAC3, codec::DTS] {
        let cmd = Link {
            bridge: Bridge::decoder(input),
            bits: 24,
            ..link
        };
        let (header, data) = encode(&cmd);
        assert_eq!(header.opcode, 0x0001_0dba);
        assert_eq!(data, words(&[0, input, 0x0001_0ddc, 99, 0, 24]));
    }
    for bridge in [
        Bridge::decoder(codec::TRUEHD),
        Bridge::decoder(Version::V4.id()),
        Bridge::Transcode(codec::EAC3, Version::V2.id(), true),
        Bridge::Transcode(Version::V3.id(), codec::AC3, true),
        Bridge::Memory(0, 7, false),
    ] {
        assert_eq!(Link { bridge, ..link }.check(), Err(Error::Format));
    }
}

#[test]
fn render_thresholds_and_switches() {
    for (setting, id_num, len, value) in [
        (Setting::Start(i64::MIN), 0x0001_0dd1, 8, 1u64 << 63),
        (Setting::End(-1), 0x0001_0dd2, 8, u64::MAX),
        (Setting::Local(true), 0x0001_2f0d, 4, 1),
        (Setting::Recover(false), 0x0001_2f0e, 4, 0),
        (Setting::Smooth(true), 0x0001_3217, 4, 1),
    ] {
        let (cmd, data) = encode(&Control {
            stream: id(),
            setting,
        });
        assert_eq!(
            (cmd.service, cmd.source, cmd.destination),
            (Service::Asm, 0x503, 0x503)
        );
        assert_eq!((cmd.opcode, cmd.reply), (0x0001_0dce, Reply::Basic));
        let mut exp = words(&[0, 0, 0, 12 + len, 0, 0x0001_0dc6, id_num, len]);
        exp.extend(value.to_le_bytes());
        assert_eq!(data, exp);
    }
}

#[test]
fn time_v3_fields_and_reply() {
    for (direction, wire) in [(Direction::Playback, 0), (Direction::Capture, 1)] {
        let (cmd, data) = encode(&Read {
            stream: id(),
            direction,
        });
        assert_eq!(
            (cmd.opcode, cmd.reply),
            (0x0001_0dcf, Reply::Service(0x0001_0dd0))
        );
        assert_eq!(data, words(&[0, 0, 0, wire, 0x0001_0dc6, 0x0001_2f0b, 40]));
    }
    let payload = words(&[
        0,
        0x0001_0dc6,
        0x0001_2f0b,
        28,
        0xffff_f123,
        u32::MAX,
        34,
        1,
        3,
        4,
        1 << 31,
    ]);
    assert_eq!(
        Clock::parse(&payload),
        Ok(Ok(Clock {
            session: -0xedd,
            render: 0x1_0000_0022,
            timestamp: 0x4_0000_0003,
            timestamp_flag: true
        }))
    );
    for n in 0..payload.len() {
        assert!(Clock::parse(&payload[..n]).is_err());
    }
    for i in [4, 8, 12, 14, 40] {
        let mut bad = payload.clone();
        bad[i] ^= 1;
        assert!(Clock::parse(&bad).is_err());
    }
    assert_eq!(Clock::parse(&words(&[9])), Ok(Err(9)));
}

fn path(layout: Layout, value: Extra<'_>) -> Options<'_> {
    Options {
        layout,
        port: Port::new(0x1001).unwrap(),
        value,
    }
}

#[test]
fn sidetone_path_and_filter_order() {
    let rx = Port::new(0x1000).unwrap();
    for (layout, start) in [(Layout::Legacy, 16), (Layout::Instances, 20)] {
        let (_, data) = encode(&path(layout, Extra::Sidetone(rx, 0x2000, true)));
        let (gain, b) = Parameter::parse(layout, &data[start..]).unwrap();
        assert_eq!(
            (gain.id, gain.data),
            (LOOPBACK_GAIN, words(&[0x2000_1000]).as_slice())
        );
        let (route, b) = Parameter::parse(layout, b).unwrap();
        assert_eq!(
            (route.id, route.data),
            (LOOPBACK_CONFIG, words(&[1, 0x0002_1000, 1]).as_slice())
        );
        assert_eq!(b.len(), 0);
        for stages in 5..=10 {
            let size = 22 * usize::from(stages);
            let coeff = vec![0x91; size];
            let filter = Iir {
                enabled: true,
                stages,
                module: SIDETONE_FILTER,
                pregain: 0x4000,
                coefficients: &coeff,
            };
            let (_, data) = encode(&path(layout, Extra::Iir(filter)));
            let (enable, b) = Parameter::parse(layout, &data[start..]).unwrap();
            assert_eq!(enable.id.parameter, 0x0001_0203);
            assert_eq!(enable.data, words(&[1]));
            let (block, b) = Parameter::parse(layout, b).unwrap();
            assert_eq!(block.id.parameter, 0x0001_0204);
            assert_eq!(&block.data[..4], words(&[0x4000_0000 | u32::from(stages)]));
            assert_eq!(&block.data[4..4 + size], coeff);
            assert_eq!(block.data.len(), 4 + size.next_multiple_of(4));
            assert!(block.data[4 + size..].iter().all(|&x| x == 0));
            assert_eq!(b.len(), 0);
        }
    }
}
#[test]
fn loopback_rejects_invalid_pairs_and_filter_extents() {
    let layout = Layout::Instances;
    let rx = Port::new(0x1000).unwrap();
    let other = Port::new(0x1002).unwrap();
    let tx = Port::new(0x1001).unwrap();
    let mut b = [0; 320];
    let source = Options {
        layout,
        port: rx,
        value: Extra::Loopback(other, 3, true),
    };
    encode(&source);
    for opt in [
        Options {
            value: Extra::Loopback(other, 2, true),
            ..source
        },
        Options {
            value: Extra::Loopback(rx, 1, true),
            ..source
        },
        Options {
            value: Extra::Sidetone(other, 0, true),
            ..source
        },
        path(layout, Extra::Sidetone(tx, 0, true)),
        path(layout, Extra::Loopback(rx, 5, false)),
        path(layout, Extra::Loopback(tx, 1, false)),
    ] {
        assert!(opt.encode(&mut b).is_err());
    }
    let bad = Iir {
        module: 1,
        stages: 5,
        pregain: 0,
        coefficients: &[0; 112],
        enabled: false,
    };
    for f in [
        bad,
        Iir { stages: 4, ..bad },
        Iir { stages: 11, ..bad },
        Iir { module: 0, ..bad },
    ] {
        assert!(path(layout, Extra::Iir(f)).encode(&mut b).is_err());
    }
}

#[test]
fn delayed_run_limit() {
    let run = |v| q6::asm::Control {
        stream: id(),
        op: q6::asm::Operation::Run(q6::asm::Start::Delay(v)),
    };
    assert_eq!(encode(&run(150_000)).1, words(&[3, 150_000, 0]));
    for bad in [150_001, 1 << 32, u64::MAX] {
        assert_eq!(run(bad).encode(&mut [0; 12]), Err(Error::Field));
    }
}
