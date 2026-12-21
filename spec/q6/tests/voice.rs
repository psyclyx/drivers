//! CVD payloads from q6voice.h and apr_audio-v2.h.
use q6::{
    Error, Id, Layout, Parameter,
    memory::Region,
    voice::{
        Activity, Area, Buffers, Calibration, Codec, Command, Control, Device, Direction, Event,
        Exchange, Focus, Format, Frame, Map, Neural, Notification, Packet, Path, Property, Rate,
        Recording, Registration, Reply, Service, Signal, State, Tap, Target, Timing, Tone,
        Transfer, Tty, Version, id, opcode as op,
    },
};
const CODEC: Codec = Codec {
    encoder: id::PCM_8K,
    decoder: id::AMR_WB,
    network: id::NETWORK_VOIP,
};
const DEV: Device = Device {
    tx: 0x1234,
    tx_topology: id::TX_DM_FLUENCE,
    rx: 0x4321,
    rx_topology: id::RX_DEFAULT,
    reference: None,
};
const M: Map = Map {
    table: 0x1_0000_0080,
    block: Region {
        address: 0x2_0000_1000,
        bytes: 0x4000,
    },
};
const A: Area = Area {
    handle: 7,
    data: M.block,
};
const FORMAT: Format<'static> = Format {
    rate: 48_000,
    bits: 24,
    channels: &[1, 2],
};
fn payload(c: Command<'_>, opcode: u32, len: usize) -> Vec<u8> {
    assert_eq!(c.route().opcode, opcode);
    let mut b = vec![0xdd; len + 3];
    assert_eq!(c.write(&mut b).unwrap(), len);
    assert_eq!(&b[len..], &[0xdd; 3]);
    if len > 0 {
        assert_eq!(c.write(&mut vec![0; len - 1]), Err(Error::Short));
    }
    b.truncate(len);
    b
}
fn words(x: &[u32]) -> Vec<u8> {
    x.iter().flat_map(|v| v.to_le_bytes()).collect()
}
#[test]
fn versions() {
    for (v, raw, commit, endpoint) in [
        (Version::Legacy, b"0.0", false, false),
        (Version::V21, b"2.1", false, false),
        (Version::V22, b"2.2", true, false),
        (Version::V23, b"2.3", true, true),
        (Version::V24, b"2.4", true, true),
    ] {
        let mut b = [0; 31];
        b[..3].copy_from_slice(raw);
        assert_eq!(Version::parse(&b), Ok(v));
        assert_eq!((v.commit(), v.endpoints()), (commit, endpoint));
    }
    assert_eq!(Version::parse(b""), Err(Error::Version));
    assert_eq!(Version::parse(b"2.5"), Err(Error::Version));
    assert_eq!(Command::Version.route().reply.opcode(), Some(0x11379));
    assert_eq!(Service::parse(9), Ok(Service::Manager));
    assert_eq!(Service::parse(8), Err(Error::Opcode));
}
#[test]
fn packed_creation_and_termination() {
    let m = Command::Manager(Control::MODEM);
    assert_eq!(payload(m, 0x110ff, 20), b"default modem voice\0");
    assert_eq!(m.route().reply, Reply::Created);
    assert!(!m.route().reply.session());
    assert_eq!(
        payload(Command::Stream(Control::VOLTE), 0x11140, 20),
        b"default volte voice\0"
    );
    assert_eq!(payload(Command::Dual(true), 0x11327, 1), [1]);
    let v = Control::voip(CODEC);
    assert_eq!(
        payload(Command::Manager(v), 0x110fe, 20),
        b"default voip\0\0\0\0\0\0\0\0"
    );
    let b = payload(Command::Stream(v), 0x110f7, 34);
    assert_eq!(
        &b[..14],
        &[2, 0, 0xcb, 15, 1, 0, 0xc7, 15, 1, 0, 0x62, 19, 1, 0]
    );
    assert_eq!(&b[14..], b"default q6 voice\0\0\0\0");
    for name in [b"".as_slice(), b"one\0two", &[65; 20]] {
        assert_eq!(
            Command::Stream(Control::Passive(name)).write(&mut [0; 34]),
            Err(Error::Field)
        );
    }
    assert_eq!(
        payload(Command::Attach(Target::Stream, 0x101), 0x1123c, 2),
        [1, 1]
    );
    assert_eq!(
        Command::Attach(Target::Processor, 0).write(&mut [0; 4]),
        Err(Error::Handle)
    );
    payload(Command::Detach(Target::Processor, 3), 0x1123f, 2);
    payload(Command::Destroy(Service::Processor), 0x1003c, 0);
}
#[test]
fn processor_handles_internal_and_external_reference() {
    let p = payload(Command::Processor(Version::V22, DEV), 0x13169, 44);
    assert_eq!(
        &p[..14],
        &[2, 0, 0x34, 0x12, 0x72, 15, 1, 0, 0x21, 0x43, 0x77, 15, 1, 0]
    );
    assert_eq!(&p[14..24], &[0x5e, 19, 1, 0, 0x7c, 15, 1, 0, 255, 255]);
    assert_eq!(&p[24..], &[0; 20]);
    assert_eq!(
        payload(Command::Processor(Version::V21, DEV), 0x112bf, 44),
        p
    );
    let d = Device {
        reference: Some(0x7f),
        ..DEV
    };
    let b = payload(Command::Device(Version::V23, d), 0x1316a, 18);
    assert_eq!(&b[..12], &p[2..14]);
    assert_eq!(&b[12..], &[0x7d, 15, 1, 0, 127, 0]);
    assert_eq!(payload(Command::Device(Version::Legacy, d), 0x112c6, 18), b);
    assert_eq!(payload(Command::Channels(4), 0x13199, 4), [4, 0, 1, 0]);
    assert_eq!(Command::Channels(5).write(&mut [0; 4]), Err(Error::Channel));
    payload(Command::Commit, 0x13198, 0);
    payload(Command::Enable(true), 0x100c6, 0);
}
#[test]
fn rates_timing_and_control() {
    for (r, op, word) in [
        (Rate::Amr(7), 0x1113e, 7),
        (Rate::Wideband(8), 0x1113f, 8),
        (Rate::Cdma(1, 4), 0x11019, 0x0004_0001),
    ] {
        assert_eq!(payload(Command::Rate(r), op, 4), words(&[word]));
    }
    for r in [
        Rate::Amr(8),
        Rate::Wideband(9),
        Rate::Cdma(3, 2),
        Rate::Cdma(0, 5),
    ] {
        assert_eq!(Command::Rate(r).write(&mut [0; 4]), Err(Error::Field));
    }
    assert_eq!(
        payload(Command::Timing(Timing::LINUX), 0x111e0, 8),
        [0, 0, 64, 31, 228, 12, 108, 32]
    );
    assert_eq!(
        Command::Timing(Timing {
            deadline: 20_000,
            ..Timing::LINUX
        })
        .write(&mut [0; 8]),
        Err(Error::Field)
    );
    assert_eq!(payload(Command::Tty(Tty::Full), 0x11196, 4), words(&[3]));
    assert_eq!(payload(Command::Media(2, 3), 0x11186, 8), words(&[2, 3]));
    for (c, op, val) in [
        (Command::Network(11), 0x1119c, 11),
        (Command::CalNetwork(4), 0x1137a, 4),
        (Command::CalMedia(6), 0x1137b, 6),
        (Command::Dtx(true), 0x1101d, 1),
        (Command::Dtmf(false), 0x11027, 0),
        (Command::OutOfBand(true), 0x1136a, 1),
        (Command::Activity(true), 0x12e56, 0x131ef),
    ] {
        assert_eq!(payload(c, op, 4), words(&[val]));
    }
    for (state, opcode) in [
        (State::Running, 0x11190),
        (State::Stopped, 0x11192),
        (State::Standby, 0x11191),
        (State::Paused, 0x1137d),
    ] {
        payload(Command::State(state), opcode, 0);
    }
}
#[test]
fn physical_mapping_and_exchange() {
    let mut desc = [0xff; 24];
    M.descriptor(&mut desc).unwrap();
    assert_eq!(desc.as_slice(), words(&[0, 0, 0, 0x1000, 2, 0x4000]));
    assert_eq!(Map::parse(M.table, &desc), Ok(M));
    desc[8] = 1;
    assert_eq!(Map::parse(M.table, &desc), Err(Error::Field));
    assert_eq!(
        Map {
            table: M.block.address,
            ..M
        }
        .check(),
        Err(Error::Address)
    );
    assert_eq!(Map { table: 1, ..M }.check(), Err(Error::Alignment));
    assert_eq!(
        payload(Command::Map(M), 0x11334, 25),
        [
            128, 0, 0, 0, 1, 0, 0, 0, 24, 0, 0, 0, 1, 128, 0, 3, 0, 0, 0, 0, 16, 0, 0, 8, 64
        ]
    );
    assert_eq!(Command::Map(M).route().reply.opcode(), Some(0x11336));
    let x = Exchange::new(7, M.block).unwrap();
    assert_eq!(
        payload(Command::Exchange(x), 0x1136b, 28),
        words(&[7, 0x2000, 2, 4096, 0x1000, 2, 4096])
    );
    assert_eq!(
        Exchange::new(
            7,
            Region {
                bytes: 4096,
                ..M.block
            }
        ),
        Err(Error::Length)
    );
    assert_eq!(
        Command::Exchange(Exchange {
            decoder: x.encoder,
            ..x
        })
        .write(&mut [0; 28]),
        Err(Error::Address)
    );
    assert_eq!(payload(Command::Unmap(7), 0x11337, 4), words(&[7]));
}
#[test]
fn calibration_registration_is_fixed_width() {
    for (kind, register, deregister) in [
        (Calibration::Stream, 0x11369, 0x1127a),
        (Calibration::StreamStatic, 0x1307d, 0x1307e),
        (Calibration::Processor, 0x11373, 0x11276),
        (Calibration::Volume, 0x11374, 0x11375),
        (Calibration::Static, 0x13079, 0x1307a),
        (Calibration::Dynamic, 0x1307b, 0x1307c),
    ] {
        let b = payload(
            Command::Register(Registration {
                kind,
                area: A,
                columns: &[3, 2, 1],
            }),
            register,
            340,
        );
        assert_eq!(&b[..16], words(&[7, 0x1000, 2, 0x4000]));
        assert_eq!(&b[16..19], &[3, 2, 1]);
        assert_eq!(&b[19..], &[0; 321]);
        payload(Command::Unregister(kind), deregister, 0);
    }
    let mut r = Registration {
        kind: Calibration::Device,
        area: A,
        columns: &[],
    };
    payload(Command::Register(r), 0x11371, 16);
    r.columns = &[1];
    assert_eq!(
        Command::Register(r).write(&mut [0; 340]),
        Err(Error::Length)
    );
    r.kind = Calibration::Stream;
    r.columns = &[0; 324];
    assert_eq!(
        Command::Register(r).write(&mut [0; 340]),
        Err(Error::Length)
    );
}
#[test]
fn graph_parameters_use_both_layouts() {
    let chan = Command::Set(
        Target::Processor,
        Layout::Legacy,
        Property::Channels(Path::Tx, FORMAT),
    );
    let b = payload(chan, 0x1133d, 68);
    assert_eq!(&b[..36], words(&[0, 0, 0, 52, 0x1316e, 0x1328e, 40, 2, 24]));
    assert_eq!(&b[36..38], &[1, 2]);
    assert_eq!(&b[38..], &[0; 30]);
    let endpoint = Command::Set(
        Target::Processor,
        Layout::Instances,
        Property::Endpoint(Path::Reference, 0x80, FORMAT),
    );
    let b = payload(endpoint, 0x13245, 76);
    assert_eq!(
        &b[..44],
        words(&[
            0,
            0,
            0,
            60,
            0x1316e,
            0,
            0x13255,
            44,
            0x80,
            0x0018_0002,
            48_000
        ])
    );
    let f = Format {
        channels: &[0],
        ..FORMAT
    };
    assert_eq!(f.check(), Err(Error::Channel));
    let mixer = Command::Set(
        Target::Processor,
        Layout::Legacy,
        Property::Stereo([0x4000, 0x4000]),
    );
    assert_eq!(
        &payload(mixer, op::SET_V2, 48)[28..],
        words(&[0, 0x0001_0002, 0x0002_0001, 0x4000_0001, 0x4000])
    );
    let mfc = Command::Set(Target::Processor, Layout::Legacy, Property::Mfc(FORMAT));
    assert_eq!(
        &payload(mfc, op::SET_V2, 100)[28..40],
        words(&[48_000, 0x0002_0010, 0x0002_0001])
    );
}
#[test]
fn stream_properties_and_calibration() {
    let p = Parameter {
        id: Id::new(id::SLOW_TALK, id::ENABLE),
        data: &[1, 0, 0, 0],
    };
    let ui = payload(Command::Ui(Layout::Instances, p), 0x13248, 20);
    assert_eq!(ui, words(&[0x10ee3, 0, 0x10e00, 4, 1]));
    for property in [
        Property::Enable(p.id, true),
        Property::Packed(&ui),
        Property::Inline(&[p]),
    ] {
        let b = payload(
            Command::Set(Target::Stream, Layout::Instances, property),
            0x13245,
            36,
        );
        assert_eq!(&b[16..], ui);
    }
    let b = payload(
        Command::Set(Target::Stream, Layout::Legacy, Property::External(A)),
        op::SET_V2,
        16,
    );
    assert_eq!(b, words(&[7, 0x1000, 2, 0x4000]));
    let err = Command::Set(Target::Stream, Layout::Legacy, Property::Packed(&ui[..8]));
    assert_eq!(err.write(&mut [0; 44]), Err(Error::Length));
}
#[test]
fn volume_mute_taps_and_ramps() {
    assert_eq!(
        payload(Command::Volume(0x1234_5678, 5000), 0x112c2, 8),
        [1, 0, 0x78, 0x56, 0x34, 0x12, 0x88, 0x13]
    );
    for t in [Target::Stream, Target::Processor] {
        let c = Command::Mute(t, Direction::Tx, true, 200);
        assert_eq!(c.route().service, t.service());
        assert_eq!(payload(c, 0x1138b, 6), [0, 0, 1, 0, 200, 0]);
    }
    assert_eq!(
        Command::Volume(1, 5001).write(&mut [0; 8]),
        Err(Error::Field)
    );
    let record = payload(Command::Record(Some(Recording::Stereo(7))), 0x112be, 14);
    assert_eq!(
        record,
        [0x79, 15, 1, 0, 0x79, 15, 1, 0, 7, 0, 0x7a, 15, 1, 0]
    );
    let record = payload(Command::Record(Some(Recording::Downlink)), op::RECORD, 14);
    assert_eq!(record[4], 0x78);
    payload(Command::Record(None), 0x11237, 0);
    assert_eq!(
        payload(Command::Playback(Some(0x8899)), 0x112bd, 2),
        [0x99, 0x88]
    );
    payload(Command::Playback(None), 0x11239, 0);
}

#[test]
fn inband_frames_and_one_way_shared_doorbells() {
    let f = Frame {
        media: id::AMR_WB,
        bytes: &[2, 3, 4],
    };
    let mut data = [0; 7];
    assert_eq!(Signal::Decode(f).write(&mut data), Ok(7));
    assert_eq!(data, [0xc7, 15, 1, 0, 2, 3, 4]);
    assert_eq!(
        Event::parse(Service::Stream, 0x11015, &data),
        Ok(Some(Event::Encoded(f)))
    );
    assert_eq!(Frame::parse(&[0; 647]), Err(Error::Length));
    assert_eq!(Signal::Consumed.route(), (Service::Stream, 0x1136d));
    assert_eq!(Signal::Ready.route(), (Service::Stream, 0x1136f));
    assert_eq!(Signal::Ready.write(&mut []), Ok(0));
    for (op, event) in [
        (0x110fc, Event::Ready(true)),
        (0x110fd, Event::Ready(false)),
        (0x11017, Event::Request),
        (0x1136c, Event::SharedEncoded),
        (0x1136e, Event::SharedRequest),
    ] {
        assert_eq!(Event::parse(Service::Stream, op, &[]), Ok(Some(event)));
        assert_eq!(Event::parse(Service::Manager, op, &[]), Ok(None));
        assert_eq!(Event::parse(Service::Stream, op, &[0]), Err(Error::Length));
    }
}
#[test]
fn oob_packet_extent_overflow_rejected() {
    let data = words(&[3, 4, u32::MAX, 1]);
    assert_eq!(Packet::parse(&data), Err(Error::Length));
    let data = words(&[3, 4, 1, 0x2001]);
    let p = Packet::parse(&data).unwrap();
    assert_eq!(
        (p.timestamp, p.frame.media, p.frame.bytes),
        (3, 4, [1].as_slice())
    );
}
#[test]
fn pcm_tap_count_push_and_notify() {
    let tx = Tap {
        path: Direction::Tx,
        transfer: Transfer::Both,
        rate: 16_000,
    };
    let rx = Tap {
        path: Direction::Rx,
        transfer: Transfer::Capture,
        rate: 8000,
    };
    assert_eq!(
        Command::Pcm(5, &[tx, tx]).write(&mut [0; 28]),
        Err(Error::Field)
    );
    assert_eq!(Command::Pcm(5, &[]).write(&mut [0; 28]), Err(Error::Field));
    let b = payload(Command::Pcm(7, &[tx, rx]), 0x11339, 28);
    assert_eq!(&b[..8], words(&[7, 2]));
    assert_eq!(&b[8..18], &[0x89, 18, 1, 0, 2, 0, 128, 62, 0, 0]);
    let push = Signal::Push(Buffers {
        path: Direction::Rx,
        output: Some(Region {
            address: 0x2000,
            bytes: 640,
        }),
        input: None,
        rate: 8000,
        channels: 1,
    });
    let mut b = [0xff; 32];
    assert_eq!(push.write(&mut b), Ok(32));
    assert_eq!(
        &b[..18],
        &[0x8a, 18, 1, 0, 1, 0, 0, 0, 0, 32, 0, 0, 0, 0, 0, 0, 128, 2]
    );
    let data = words(&[id::HOST_RX, 5, 0x2000, 0, 0, 0, 0x0280_0140, 0x0001_1f40]);
    let n = Notification::parse(&data).unwrap();
    assert_eq!(n.filled, 320);
    assert_eq!(n.requested, 640);
    assert!(n.tick());
    assert_eq!(n.path, Direction::Rx);
    assert_eq!(
        Event::parse(Service::Processor, 0x1133b, &data),
        Ok(Some(Event::Pcm(n)))
    );
    assert_eq!(Notification::parse(&data[..28]), Err(Error::Length));
    payload(Command::EndPcm, 0x1100b, 0);
}
#[test]
fn focus_and_activity() {
    let f = Focus {
        angles: [0, 45, 90, 135, 180, 225, 270, 315],
        enables: [1; 8],
        gain_step: 20,
    };
    let b = payload(Command::Focus(f), 0x13133, 26);
    assert_eq!(Focus::parse(&b), Ok(f));
    assert_eq!(Focus::parse(&b[..24]), Err(Error::Length));
    assert_eq!(Command::GetFocus.route().reply.opcode(), Some(0x13135));
    payload(Command::GetFocus, 0x13134, 0);
    payload(Command::Source(A), 0x13136, 16);
    let mut data = [0; 384];
    data[8] = 44;
    data[375] = 87;
    data[376] = 12;
    let report = Activity::parse(&data).unwrap();
    assert_eq!(report.talker, 44);
    assert_eq!(report.strength[359], 87);
    assert_eq!(Activity::parse(&data[..375]), Err(Error::Length));
    let neural = Neural::parse(&data).unwrap();
    assert_eq!(neural.time, 12);
    assert_eq!(neural.speakers[2], 44);
}
#[test]
fn tone_pairs_and_mic_breaks() {
    for (low, keys) in [
        (697, b"123A"),
        (770, b"456B"),
        (852, b"789C"),
        (941, b"*0#D"),
    ] {
        for (i, high) in [1209, 1336, 1477, 1633].into_iter().enumerate() {
            assert_eq!(Tone { low, high }.symbol(), Some(keys[i]));
        }
    }
    assert_eq!(Tone { low: 1, high: 1209 }.symbol(), None);
    let b = words(&[0x04b9_02b9]);
    let t = Tone {
        low: 697,
        high: 1209,
    };
    assert_eq!(
        Event::parse(Service::Stream, 0x1101a, &b),
        Ok(Some(Event::Tone(t)))
    );
    for (raw, on) in [(0x131f3, true), (0x131f4, false)] {
        assert_eq!(
            Event::parse(Service::Manager, 0x131f0, &words(&[raw])),
            Ok(Some(Event::Microphone(on)))
        );
    }
}
proptest::proptest! {
#[test]
fn packet_roundtrip(timestamp:u32,media:u32,bytes in proptest::collection::vec(proptest::num::u8::ANY,0..128)){
let packet=Packet{timestamp,frame:Frame{media,bytes:&bytes}};
let mut data=[0xdd;140];
let size=packet.write(&mut data).unwrap();
proptest::prop_assert_eq!(Packet::parse(&data),Ok(packet));
proptest::prop_assert_eq!(Packet::parse(&data[..size-1]),Err(Error::Length));
}
#[test]
fn any_response_length_is_bounded(data in proptest::collection::vec(proptest::num::u8::ANY,0..420)){
let _=Version::parse(&data);let _=Neural::parse(&data);let _=Activity::parse(&data);let _=Focus::parse(&data);
for(service,opcode) in [(Service::Processor,op::NOTIFY),(Service::Manager,op::ACTIVITY),(Service::Stream,op::TONE),(Service::Stream,op::ENCODER)]{let _=Event::parse(service,opcode,&data);}
if let Ok(pkt)=Packet::parse(&data){proptest::prop_assert!(pkt.frame.bytes.len()+12<=data.len());}
}
}

#[test]
fn cvd_access_is_an_unaligned_permission_mask() {
    use q6::voice::Access;
    let linux = payload(Command::Map(M), 0x11334, 25);
    for (access, bits) in [
        (Access::Read, 1u32),
        (Access::Write, 2),
        (Access::ReadWrite, 3),
    ] {
        let cmd = Command::MapWithAccess(M, access);
        assert_eq!(cmd.route(), Command::Map(M).route());
        let body = payload(cmd, 0x11334, 25);
        assert_eq!(&body[..15], &linux[..15]);
        assert_eq!(&body[15..19], &bits.to_le_bytes());
        assert_eq!(&body[19..], &linux[19..]);
    }
}
