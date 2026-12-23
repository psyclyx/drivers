//! ADM open, matrix and postprocessor routes.
mod common;
use common::{encode, words};
use q6::{
    Command, Error, Reply, Service, Target,
    adm::{
        Close, Connect, Copp, Endpoint, Gain, Map, Matrix, Mute, Open, Path, Ramps, Route, Version,
    },
    afe::Port,
    asm::Performance,
    pcm::Channels,
};
fn endpoint(port: u16, channels: u8) -> Endpoint {
    Endpoint {
        port: Port::new(port).unwrap(),
        rate: 48000,
        bits: 16,
        channels: Channels::standard(channels, false).unwrap(),
    }
}
fn rx(v: Version) -> Open {
    Open::single(
        v,
        Path::Playback,
        Performance::LowLatency,
        0x10312,
        endpoint(0xb030, 2),
    )
}
#[test]
fn packed_and_fixed_endpoints() {
    let (cmd, b) = encode(&rx(Version::V5));
    assert_eq!(
        (cmd.service, cmd.opcode, cmd.reply),
        (Service::Adm, 0x10326, Reply::Service(0x10329))
    );
    assert_eq!((cmd.source, cmd.destination), (0xb030, 0xb030));
    assert_eq!(
        b,
        words(&[0x12000, 0xffff_b030, 0x10312, 0x10_0002, 48000, 0x201, 0])
    );
    let open = Open {
        native_bits: true,
        native_channels: true,
        ..rx(Version::V8)
    };
    let (cmd, b) = encode(&open);
    assert_eq!((cmd.opcode, cmd.reply), (0x1036a, Reply::Service(0x1036b)));
    assert_eq!(
        b,
        words(&[
            0x13800,
            0x10312,
            0xffff_b030,
            0xffff,
            0x10_0002,
            48000,
            0x201
        ])
    );
    let mut bad = Open {
        version: Version::V5,
        ..open
    };
    assert_eq!(bad.encode(&mut [0; 64]), Err(Error::Version));
    bad.path = Path::Capture;
    assert_eq!(bad.encode(&mut [0; 64]), Err(Error::Port));
}
#[test]
fn echo_reference_and_large_channel_maps() {
    let mut open = Open {
        primary: endpoint(0xb031, 1),
        path: Path::Live,
        reference: Some(endpoint(0xb030, 2)),
        ..rx(Version::V6)
    };
    let (cmd, b) = encode(&open);
    assert_eq!((cmd.opcode, cmd.reply), (0x10356, Reply::Service(0x10357)));
    assert_eq!(
        b,
        words(&[
            0x22000,
            0xb030_b031,
            0x10312,
            0x10_0001,
            48000,
            3,
            0,
            0x10_0002,
            48000,
            0x201,
            0
        ])
    );
    open.reference = Some(endpoint(0xb030, 10));
    assert_eq!(open.encode(&mut [0; 128]), Err(Error::Channel));
    open.version = Version::for_api(3, true);
    let b = encode(&open).1;
    assert_eq!(b.len(), 16 + 12 + 20);
    assert_eq!(&b[28..36], words(&[0x10_000a, 48000]));
    assert_eq!(&b[46..48], &[0, 0]);
}
#[test]
fn handle_zero_is_valid() {
    assert_eq!(Copp::parse(&words(&[42])), Ok(Err(42)));
    assert_eq!(Copp::parse(&words(&[0, 255])), Err(Error::Handle));
    // The reserved half may hold anything.
    let copp = Copp::parse(&words(&[0, 0xabcd_0001])).unwrap().unwrap();
    assert_eq!(copp.id(), 1);
    let copp = Copp::parse(&words(&[0, 0])).unwrap().unwrap();
    let port = endpoint(0x1000, 2).port;
    assert_eq!(
        copp.target(port),
        Target::Device {
            port: 0x1000,
            copp: 0
        }
    );
    let (cmd, b) = encode(&Close { port, copp });
    assert_eq!(
        (cmd.opcode, cmd.source, cmd.destination),
        (0x10327, 0x1000, 0)
    );
    assert_eq!(b.len(), 0);
}
#[test]
fn session_nodes_round_up_individually() {
    let a = Copp::new(1).unwrap();
    let b = Copp::new(3).unwrap();
    let routes = [
        Route {
            session: 4,
            devices: &[a],
        },
        Route {
            session: 5,
            devices: &[b, a],
        },
    ];
    let map = Map {
        matrix: Matrix::Rx,
        routes: &routes,
    };
    let (cmd, buf) = encode(&map);
    assert_eq!(cmd.opcode, 0x10325);
    assert_eq!(buf, words(&[0, 2, 0x10004, 1, 0x20005, 0x10003]));
    for matrix in [Matrix::CompressedRx, Matrix::CompressedTx, Matrix::Listen] {
        assert_eq!(encode(&Map { matrix, ..map }).0.opcode, 0x1033d);
    }
    let duplicate = Map {
        routes: &[routes[0], routes[0]],
        ..map
    };
    assert_eq!(duplicate.encode(&mut [0; 48]), Err(Error::Port));
    let duplicate = Map {
        routes: &[Route {
            session: 1,
            devices: &[a, a],
        }],
        ..map
    };
    assert_eq!(duplicate.encode(&mut [0; 48]), Err(Error::Handle));
}
#[test]
fn matrix_control_and_direct_connection() {
    let gains = [Gain {
        session: 3,
        device: None,
        duration_ms: 25,
        step_ms: 1,
        channels: &[8192, 4096, 0],
    }];
    let ramps = Ramps {
        matrix: Matrix::Tx,
        extended: true,
        gains: &gains,
    };
    assert_eq!(
        encode(&ramps).1,
        words(&[1, 1, 0xffff_0003, 0x10019, 0x10000, 3, 0x1000_2000, 0])
    );
    assert_eq!(
        encode(&Ramps {
            extended: false,
            ..ramps
        })
        .1
        .len(),
        36
    );
    let mute = Mute {
        matrix: Matrix::Rx,
        extended: false,
        session: 1,
        device: None,
        duration_ms: 32,
        channels: &[true, false, true],
    };
    assert_eq!(encode(&mute).1, words(&[0, 0xffff_0001, 0x10001, 0, 32]));
    assert_eq!(
        encode(&Mute {
            extended: true,
            ..mute
        })
        .1,
        words(&[0, 0xffff_0001, 0x10020, 0x10003, 1])
    );
    let direct = Connect {
        port: Port::new(0x1001).unwrap(),
        session: 3,
        rate: 48000,
        channels: 2,
    };
    assert_eq!(encode(&direct).1, words(&[0x1001_0301, 2, 48000]));
}
