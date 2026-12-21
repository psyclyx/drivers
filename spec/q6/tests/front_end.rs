//! AFE device interfaces, clocks and proxy byte vectors.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Parameter, Parameters, Reply, Service,
    afe::{
        Action, Attribute, Block, Clock, ClockSet, Config, Control, Data, Divider, Extra, Group,
        GroupConfig, Hardware, Interface, Kind, MODE_BYTES, Media, Mux, Options, Pcm, Port, Proxy,
        ProxyEvent, ProxyOp, ProxyStatus, SlotMap, Tdm, Usb, Vote,
    },
    memory::{External, Handle, Region},
};
const STEREO: Media = Media {
    rate: 48000,
    bits: 24,
    channels: 2,
    data: Data::Pcm,
};
fn port(id: u16) -> Port {
    Port::new(id).unwrap()
}
fn mode(id: u16, interface: Interface<'_>) -> Config<'_> {
    Config {
        padded: None,
        ..Config::linux(port(id), Layout::Instances, STEREO, interface)
    }
}
fn params(data: &[u8]) -> Parameter<'_> {
    let (p, rest) = Parameter::parse(Layout::Instances, &data[20..]).unwrap();
    assert_eq!(rest.len(), 0);
    p
}
#[test]
fn dma_port_headers_and_legacy_padding() {
    let cfg = mode(0xb032, Interface::CodecDma(0x21));
    let (cmd, b) = encode(&cfg);
    assert_eq!(cmd.service, Service::Afe);
    assert_eq!(cmd.opcode, 0x100fa);
    assert_eq!(
        b,
        words(&[
            0xb032,
            0,
            0,
            0,
            32,
            0x1020c,
            0,
            0x102b8,
            16,
            1,
            48000,
            24,
            0x0021_0002
        ])
    );
    let legacy = Config::linux(cfg.port, Layout::Legacy, STEREO, cfg.interface);
    let (cmd, b) = encode(&legacy);
    assert_eq!(cmd.opcode, 0x100ef);
    assert_eq!(b.len(), 28 + usize::from(MODE_BYTES));
    assert_eq!(
        &b[..28],
        words(&[0x00d8_b032, 0, 0, 0, 0x1020c, 0x102b8, 204])
    );
    assert_eq!(&b[28..44], words(&[1, 48000, 24, 0x21_0002]));
    assert!(b[44..].iter().all(|&v| v == 0));
    let short = Config {
        padded: Some(12),
        ..cfg
    };
    assert_eq!(short.encode(&mut [0; 128]), Err(Error::Length));
    assert_eq!(
        Config {
            interface: Interface::CodecDma(3),
            port: port(0x1001),
            ..cfg
        }
        .encode(&mut [0; 96]),
        Err(Error::Port)
    );
    assert_eq!(
        Config {
            interface: Interface::CodecDma(1),
            ..cfg
        }
        .encode(&mut [0; 96]),
        Err(Error::Channel)
    );
    let packed = Config {
        media: Media {
            data: Data::Packed16,
            ..STEREO
        },
        ..cfg
    };
    assert_eq!(
        params(&encode(&packed).1).data,
        words(&[1, 48000, 0x60018, 0x21_0002])
    );
}
#[test]
fn port_direction_and_start_stop() {
    for id in [0x1000, 0x8002, 0x8005, 0xb03e] {
        assert_eq!(port(id).direction(), Direction::Playback);
    }
    for id in [0x1001, 0x8003, 0x8004, 0xb021] {
        assert_eq!(port(id).direction(), Direction::Capture);
    }
    for id in [0, 0x3003, 0xb03d, 0xb03f, 0xffff] {
        assert_eq!(Port::new(id), Err(Error::Port));
    }
    for (action, op, word) in [
        (Action::Start, 0x100e5, 0x8001),
        (Action::Stop, 0x100e6, 0x8001),
        (Action::Timer(true), 0x100cf, 0x18001),
        (Action::StopTimer, 0x100d0, 0x8001),
    ] {
        let (cmd, b) = encode(&Control {
            port: port(0x8001),
            action,
        });
        assert_eq!(cmd.opcode, op);
        assert_eq!(b, words(&[word]));
    }
    assert_eq!(
        Control {
            port: port(0x1000),
            action: Action::Timer(false)
        }
        .encode(&mut [0; 4]),
        Err(Error::Port)
    );
}
#[test]
fn hardware_handle_roundtrip() {
    let (cmd, b) = encode(&Hardware::lpass(Block::Digital));
    assert_eq!(cmd.opcode, 0x100f4);
    assert_eq!(cmd.reply, Reply::Service(0x100f5));
    assert_eq!(b, b"\x04\x00\x00\x00LPASS_H\0");
    assert_eq!(Vote::parse(Block::Digital, &[0; 4]), Err(Error::Handle));
    let vote = Vote::parse(Block::Digital, &[1, 0, 0, 0x80]).unwrap();
    let (cmd, b) = encode(&Hardware::Release(vote));
    assert_eq!(cmd.opcode, 0x100f6);
    assert_eq!(b, words(&[4, 0x8000_0001]));
    assert_eq!(
        Hardware::Acquire(Block::Macro, [1; 8]).encode(&mut [0; 12]),
        Err(Error::Field)
    );
}
#[test]
fn clock_set_legacy_and_fractional() {
    let clock = Clock::internal(0x307, 12_288_000);
    let legacy = ClockSet {
        layout: Layout::Legacy,
        clock,
        enable: true,
    };
    let (cmd, b) = encode(&legacy);
    assert_eq!(cmd.opcode, 0x100f3);
    assert_eq!(
        b,
        words(&[
            32, 0, 0, 0, 0x1028f, 0x10290, 20, 1, 0x307, 12_288_000, 1, 1
        ])
    );
    let divider = Some(Divider {
        twice: 6,
        m: 1,
        n: 2,
        d: 1,
    });
    let clock = Clock {
        attribute: Attribute::Divisor,
        root: 2,
        divider,
        ..clock
    };
    let (cmd, b) = encode(&ClockSet {
        layout: Layout::Instances,
        clock,
        enable: false,
    });
    assert_eq!(cmd.opcode, 0x100fc);
    assert_eq!(
        b,
        words(&[
            0, 0, 0, 52, 0x1028f, 0, 0x102e6, 36, 1, 0x307, 12_288_000, 0x2_0003, 0, 6, 1, 2, 1
        ])
    );
    let mux = Mux {
        layout: Layout::Instances,
        name: b"source",
        value: 3,
    };
    let b = encode(&mux).1;
    assert_eq!(&b[32..39], b"source\0");
    assert!(b[39..160].iter().all(|&v| v == 0));
    assert_eq!(&b[160..], 3u32.to_le_bytes());
    assert_eq!(
        Mux {
            name: b"a\0b",
            ..mux
        }
        .encode(&mut [0; 180]),
        Err(Error::Field)
    );
}
#[test]
fn usb_setup_then_payload() {
    let usb = Usb {
        token: 0x10002,
        big_endian: true,
        interval: 250,
    };
    let cfg = mode(0x7001, Interface::Usb(usb));
    for (option, (id, v)) in usb.setup(cfg.port, cfg.layout).into_iter().zip([
        (0x102a5, 0x10002),
        (0x102aa, 1),
        (0x102b7, 250),
    ]) {
        let b = encode(&option).1;
        let p = params(&b);
        assert_eq!(p.id.parameter, id);
        assert_eq!(p.data, words(&[1, v]));
    }
    assert_eq!(
        params(&encode(&cfg).1).data,
        words(&[1, 48000, 0x2_0018, 0, 0x10002, 1, 250])
    );
}
fn tdm() -> Tdm {
    Tdm {
        sync: 1,
        internal: true,
        slots: 8,
        drive: true,
        invert: false,
        delay: 1,
        width: 32,
        mask: 0x81,
    }
}
#[test]
fn tdm_slot_maps_and_multiport_groups() {
    let t = tdm();
    let cfg = mode(0x9010, Interface::Tdm(t));
    assert_eq!(
        params(&encode(&cfg).1).data,
        words(&[1, 2, 48000, 24, 0x10000, 0x80001, 1, 0x20_0001, 0x81])
    );
    let bad = mode(0x9010, Interface::Tdm(Tdm { mask: 0x100, ..t }));
    assert_eq!(bad.encode(&mut [0; 128]), Err(Error::Field));
    for extended in [true, false] {
        let map = SlotMap {
            extended,
            bits: 24,
            lsb: true,
            offsets: &[0, 28],
        };
        let opt = Options {
            port: cfg.port,
            layout: cfg.layout,
            value: Extra::Slots(map),
        };
        let b = encode(&opt).1;
        let p = params(&b);
        assert_eq!(p.id.module, 0x1028a);
        assert_eq!(p.data.len(), if extended { 76 } else { 28 });
        assert_eq!(
            &p.data[..16],
            words(&[if extended { 2 } else { 1 }, 0x18_0002, 1, 0x1c_0000])
        );
        assert!(p.data[16..].iter().all(|&v| v == 255));
    }
    let ports = [cfg.port, port(0x9012)];
    let group = Group {
        id: 0x50,
        layout: Layout::Instances,
        config: GroupConfig::Tdm(STEREO, t, &ports),
    };
    let b = encode(&group).1;
    let (p, rest) = Parameter::parse(Layout::Instances, &b[16..]).unwrap();
    assert_eq!(rest.len(), 0);
    assert_eq!(p.id.parameter, 0x1029e);
    assert_eq!(
        p.data,
        words(&[
            1,
            0x50,
            0x9012_9010,
            u32::MAX,
            u32::MAX,
            u32::MAX,
            2,
            48000,
            24,
            0x0020_0008,
            0x81
        ])
    );
    for op in [
        GroupConfig::Lanes(3),
        GroupConfig::Enable(true),
        GroupConfig::Enable(false),
    ] {
        let b = encode(&Group {
            config: op,
            ..group
        })
        .1;
        assert_eq!(b.len(), 36);
    }
}
#[test]
fn supported_front_end_families() {
    let members = [(port(0x1002), 2)];
    let pcm = Pcm {
        aux: false,
        internal: true,
        frame: 2,
        quantization: 2,
        drive: true,
        slots: [1, 2, 0, 0],
    };
    for (id, interface, key, len) in [
        (0x1000, Interface::I2s(1, true), 0x1020d, 20),
        (0x1300, Interface::MetaI2s(&members, true), 0x102c5, 32),
        (0x1009, Interface::Dmic(6), 0x1020f, 12),
        (0x1013, Interface::Aux(pcm), 0x1020e, 32),
        (0x6020, Interface::Display(1), 0x10210, 16),
        (0x2001, Interface::Proxy(32, 2, 8, 16, true), 0x10213, 24),
        (0x3002, Interface::Internal, 0x10211, 12),
        (0x4012, Interface::Slimbus(1, &[131, 146]), 0x10212, 24),
        (0x5001, Interface::Spdif(1), 0x10244, 20),
        (0x8003, Interface::Pseudo(false), 0x10219, 16),
    ] {
        assert_eq!(port(id).kind(), interface.kind());
        let mut config = mode(id, interface);
        if interface.kind() == Kind::Proxy {
            config.media.bits = 16;
        }
        if interface.kind() == Kind::Aux {
            config.media.bits = 16;
            config.media.rate = 8_000;
        }
        let b = encode(&config).1;
        let p = params(&b);
        assert_eq!(p.id.parameter, key);
        assert_eq!(p.data.len(), len);
    }
    assert_eq!(port(0x6020).kind(), Kind::Display);
    let b = encode(&Options {
        port: port(0x6020),
        layout: Layout::Instances,
        value: Extra::Display(1, 2),
    })
    .1;
    let mut records = Parameters::new(Layout::Instances, &b[20..]);
    assert_eq!(records.next().unwrap().unwrap().data, words(&[1, 1]));
    assert_eq!(records.next().unwrap().unwrap().data, words(&[1, 2]));
    assert!(records.next().is_none());
}
#[test]
fn proxy_direction_and_apr_route() {
    let buf = External {
        handle: Handle::new(Service::Afe, 2).unwrap(),
        data: Region {
            address: 0x1060,
            bytes: 256,
        },
    };
    let read = Proxy {
        port: port(0x2000),
        op: ProxyOp::Read(buf),
    };
    let (cmd, b) = encode(&read);
    assert_eq!((cmd.opcode, cmd.destination), (0x100ee, 0x2000));
    assert_eq!(b, words(&[0x2000, 0x1060, 0, 2, 256]));
    let write = Proxy {
        op: ProxyOp::Write(buf),
        ..read
    };
    assert_eq!(write.encode(&mut [0; 24]), Err(Error::Port));
    assert_eq!(
        encode(&Proxy {
            port: port(0x2001),
            ..write
        })
        .0
        .destination,
        0
    );
    assert_eq!(
        ProxyStatus::parse(&words(&[0x0003_2001])).unwrap().event,
        ProxyEvent::High
    );
    assert_eq!(ProxyStatus::parse(&words(&[0x0003_3001])), Err(Error::Port));
}

#[test]
fn serial_line_groups() {
    use q6::afe::{i2s_lines, i2s_mode};
    let mut valid = 0;
    for mask in 0..=u8::MAX {
        if let Ok(mode) = i2s_mode(mask) {
            assert_eq!(i2s_lines(mode), Ok(mask));
            valid += 1;
        }
    }
    assert_eq!(valid, 19);
    for (mode, mask) in [
        (1, 1),
        (6, 12),
        (11, 0x7f),
        (16, 128),
        (18, 0xc0),
        (19, 0xf0),
    ] {
        assert_eq!(i2s_lines(mode), Ok(mask));
    }
    for mode in [0, 20, u16::MAX] {
        assert_eq!(i2s_lines(mode), Err(Error::Field));
    }
    for mask in [0, 5, 0x60, 0x81] {
        assert_eq!(i2s_mode(mask), Err(Error::Field));
    }
}

#[test]
fn regular_and_grouped_tdm_lane_masks_use_distinct_targets() {
    use q6::afe;
    for (layout, regular, grouped, head) in [
        (Layout::Instances, 0x100fa, 0x100fc, 20),
        (Layout::Legacy, 0x100ef, 0x100f3, 16),
    ] {
        for (id, group) in [(0x9000, 0x9100), (0x901f, 0x9111), (0x909e, 0x9190)] {
            let p = port(id);
            assert_eq!(p.tdm_group(), Some(group));
            for mask in [1, 0x8001, 0x5555, u16::MAX] {
                let value = Extra::TdmLanes(mask);
                let opt = Options {
                    port: p,
                    layout,
                    value,
                };
                let (cmd, data) = encode(&opt);
                assert_eq!(cmd.opcode, regular);
                assert_eq!(&data[..2], &id.to_le_bytes());
                let (param, rest) = Parameter::parse(layout, &data[head..]).unwrap();
                assert_eq!(rest.len(), 0);
                assert_eq!(param.id.module, afe::AFE_MODULE_AUDIO_DEV_INTERFACE);
                assert_eq!(param.id.parameter, 0x102c1);
                assert_eq!(
                    param.data,
                    words(&[u32::from(id) | (u32::from(mask) << 16)])
                );
                let single = Group {
                    id,
                    layout,
                    config: GroupConfig::Lanes(mask),
                };
                assert_eq!(encode(&single), (cmd, data));
                let (cmd, bytes) = encode(&Group {
                    id: group,
                    ..single
                });
                assert_eq!(cmd.opcode, grouped);
                let (param, rest) = Parameter::parse(layout, &bytes[16..]).unwrap();
                assert_eq!(rest.len(), 0);
                assert_eq!(param.id.module, afe::AFE_MODULE_GROUP_DEVICE);
                assert_eq!(param.id.parameter, 0x102c1);
                assert_eq!(
                    param.data,
                    words(&[u32::from(group) | (u32::from(mask) << 16)])
                );
            }
            for endpoint in [id, group] {
                let request = Group {
                    id: endpoint,
                    layout,
                    config: GroupConfig::Lanes(0),
                };
                assert_eq!(request.encode(&mut [0; 64]), Err(Error::Field));
            }
        }
        let p = port(0x1000);
        assert_eq!(p.tdm_group(), None);
        let opt = Options {
            port: p,
            layout,
            value: Extra::TdmLanes(3),
        };
        assert_eq!(opt.encode(&mut [0; 64]), Err(Error::Port));
    }
}
