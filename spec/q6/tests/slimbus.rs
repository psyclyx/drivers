//! SlimBus shared channels and global codec configuration records.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Parameter, Parameters,
    afe::{
        Config, Data, Extra, Interface, Media, Options,
        slimbus::{self, Codec, Detection, Field, Page, Profile, Setup, Slave, SlavePort},
    },
};
const FIELD: Field = Field {
    address: 0x1234,
    kind: 7,
    mask: 0xf0,
    bits: 8,
    scale: 1,
};
const SLAVE: Slave = Slave {
    enumeration: [1, 2, 3, 4, 5, 6],
    tx: 2,
    rx: 17,
};
fn media() -> Media {
    Media {
        rate: 44100,
        bits: 16,
        channels: 2,
        data: Data::Pcm,
    }
}
#[test]
fn shared_channels() {
    let p = slimbus::port(4, Direction::Playback).unwrap();
    assert_eq!(p.id(), 0x4008);
    assert!(slimbus::port(10, Direction::Capture).is_err());
    let cfg = Config {
        padded: None,
        ..Config::linux(
            p,
            Layout::Instances,
            media(),
            Interface::Slimbus(1, &[128, 255]),
        )
    };
    let (_, b) = encode(&cfg);
    let (param, tail) = Parameter::parse(Layout::Instances, &b[20..]).unwrap();
    assert_eq!(tail.len(), 0);
    assert_eq!(param.id.parameter, slimbus::AFE_PARAM_ID_SLIMBUS_CONFIG);
    assert_eq!(
        param.data,
        words(&[1, 0x0010_0001, 0x0002_0000, 0xff80, 0, 44100])
    );
    for interface in [
        Interface::Slimbus(2, &[128, 255]),
        Interface::Slimbus(0, &[127, 128]),
        Interface::Slimbus(1, &[200, 200]),
        Interface::Slimbus(0, &[128]),
    ] {
        assert!(Config { interface, ..cfg }.encode(&mut [0; 512]).is_err());
    }
}
#[test]
fn activity_detection() {
    let port = slimbus::port(8, Direction::Capture).unwrap();
    let slave = SlavePort {
        device: 0,
        pgd: 3,
        interface: 4,
        bits: 16,
        data: Data::Pcm,
        ports: &[21, 22],
    };
    let set = Options {
        port,
        layout: Layout::Instances,
        value: Extra::SlimSlave(slave),
    };
    let b = encode(&set).1;
    let (msg, tail) = Parameter::parse(set.layout, &b[20..]).unwrap();
    assert_eq!(tail.len(), 0);
    assert_eq!(msg.id, slimbus::SLAVE_PORT);
    assert_eq!(
        msg.data,
        words(&[
            1,
            0x0003_0000,
            0x0010_0004,
            0x0002_0000,
            0x0016_0015,
            0,
            0,
            0
        ])
    );
    for bad in [&[1, 1][..], &[32], &[], &[0; 9]] {
        let value = Extra::SlimSlave(SlavePort {
            ports: bad,
            ..slave
        });
        assert_eq!(
            Options { value, ..set }.encode(&mut [0; 200]),
            Err(Error::Channel)
        );
    }
    let mad = Options {
        value: Extra::Detection(Detection::Ultrasound, true),
        ..set
    };
    let b = encode(&mad).1;
    let (msg, _) = Parameter::parse(mad.layout, &b[20..]).unwrap();
    assert_eq!(msg.id, slimbus::MAD_CTRL);
    assert_eq!(msg.data, words(&[1, 0x0001_0004]));
    let port = slimbus::port(0, Direction::Playback).unwrap();
    assert_eq!(
        Options { port, ..mad }.encode(&mut [0; 200]),
        Err(Error::Port)
    );
}
#[test]
fn global_codec_order() {
    let fields = [FIELD; 29];
    for layout in [Layout::Legacy, Layout::Instances] {
        let profile = Profile {
            page: Some(Page {
                enable: true,
                processor: 3,
            }),
            fields: &fields,
            slave: SLAVE,
        };
        let mut commands = Vec::new();
        let mut records = Vec::new();
        for cmd in profile.commands(layout, 492).unwrap() {
            let (packet, b) = encode(&cmd);
            assert!(packet.len <= 492);
            commands.push(packet.opcode);
            for message in Parameters::new(layout, &b[16..]) {
                let p = message.unwrap();
                records.push((p.id, p.data.to_vec()));
            }
        }
        let global = if layout == Layout::Legacy {
            0x0001_00f3
        } else {
            0x0001_00fc
        };
        assert_eq!(commands, vec![global; 6]);
        assert_eq!(records.len(), 32);
        assert_eq!(records[0], (slimbus::PAGE, words(&[1, 1, 3])));
        for field in &records[1..30] {
            assert_eq!(
                *field,
                (slimbus::REGISTER, words(&[1, 0x1234, 7, 0xf0, 0x0001_0008]))
            );
        }
        assert_eq!(
            records[30],
            (
                slimbus::SLAVE,
                words(&[1, 0x0403_0201, 0x0605, 0x0011_0002])
            )
        );
        assert_eq!(records[31], (slimbus::INITIALIZE, vec![]));
        assert!(profile.commands(layout, 52).is_err());
    }
}
#[test]
fn codec_constraints() {
    let layout = Layout::Instances;
    for setup in [
        Setup::Registers(&[]),
        Setup::Page(Page {
            enable: true,
            processor: 4,
        }),
        Setup::Slave(Slave { tx: 32, ..SLAVE }),
        Setup::Registers(&[Field {
            mask: 0x100,
            ..FIELD
        }]),
        Setup::Registers(&[Field { mask: 0, ..FIELD }]),
    ] {
        assert!(Codec { layout, setup }.encode(&mut [0; 80]).is_err());
    }
    let unpaged = Profile {
        page: None,
        fields: &[],
        slave: SLAVE,
    };
    let mut cmds = unpaged.commands(layout, 48).unwrap();
    assert_eq!(cmds.next().unwrap().setup, Setup::Slave(SLAVE));
    assert_eq!(cmds.next().unwrap().setup, Setup::Initialize);
    assert!(cmds.next().is_none());
}
