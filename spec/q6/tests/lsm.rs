//! Listen wire vectors, including the two forms of 12-byte header.
use q6::{
    Command, Encoded, Error, Id, Reply, Service,
    lsm::{
        Action, Detection, Event, Get, Layout, Media, Mode, Open, Property, ReadDone, Record,
        Request, Session, Stage, Status, Value, id, opcode as op,
    },
    memory::{External, Handle, Region},
};
const PAGE: Region = Region {
    address: 0x1_0000_1000,
    bytes: 4096,
};
const PORT: Id = Id::new(id::FRAMEWORK, id::PORT);
fn mapping() -> External {
    External {
        data: PAGE,
        handle: Handle::new(Service::Lsm, 41).unwrap(),
    }
}
fn request(action: Action<'_>) -> Request<'_> {
    Request {
        session: Session::new(5).unwrap(),
        action,
    }
}
fn encode(action: Action<'_>, opcode: u32) -> (Encoded, Vec<u8>) {
    let mut dst = [0xa5; 128];
    let req = request(action);
    let c = req.encode(&mut dst).unwrap();
    assert_eq!(c.service, Service::Lsm);
    assert_eq!(c.opcode, opcode);
    if c.len != 0 {
        assert_eq!(req.encode(&mut [0; 128][..c.len - 1]), Err(Error::Short));
    }
    assert!(dst[c.len..].iter().all(|&b| b == 0xa5));
    (c, dst[..c.len].to_vec())
}
fn words(input: &[u32]) -> Vec<u8> {
    input.iter().flat_map(|v| v.to_le_bytes()).collect()
}
fn prop(value: Property<'_>) -> Vec<u8> {
    let mut b = [0xed; 120];
    let n = Record {
        id: PORT,
        property: value,
    }
    .encode(Layout::V2, &mut b)
    .unwrap();
    let (v, rest) = Layout::V2.parse(&b[..n]).unwrap();
    assert_eq!(v.id, PORT);
    assert_eq!(rest.len(), 0);
    v.data.to_vec()
}
#[test]
fn ports_and_session_tokens() {
    for id in 1..=8 {
        let session = Session::new(id).unwrap();
        assert_eq!(Session::from_port(session.port()), Ok(session));
        assert_eq!(session.port(), 0x101 * u16::from(id));
        assert_eq!(session.token(0, false), u32::from(id));
        assert_eq!(
            session.token(0x1234, true),
            0x1234_0000 | (u32::from(id) << 8)
        );
    }
    for invalid in [0, 1, 0x109, 0x0909, 0xffff] {
        assert_eq!(Session::from_port(invalid), Err(Error::Port));
    }
}
#[test]
fn alternate_mapping_and_service_routes() {
    let (c, b) = encode(Action::Map(PAGE), op::MAP);
    assert_eq!(
        (c.source, c.destination, c.reply),
        (0, 5, Reply::Service(0x0001_2a80))
    );
    assert_eq!(b, words(&[0x0001_0003, 0, 0x1000, 1, 4096]));
    let ext = mapping();
    let (unmap, b) = encode(Action::Unmap(ext.handle), op::UNMAP);
    assert_eq!((unmap.source, unmap.destination, b), (0, 5, words(&[41])));
    let (topologies, b) = encode(Action::Topologies(ext), op::ADD);
    assert_eq!((topologies.source, topologies.destination), (0x0505, 0));
    assert_eq!(b, words(&[0x1000, 1, 41, 4096]));
    let (r, b2) = encode(Action::Read(ext), op::READ);
    assert_eq!(b, b2);
    assert_eq!(r.reply, Reply::Event(op::READ_DONE));
    assert_eq!((r.source, r.destination), (0x0505, 0x0505));
    assert_eq!(
        encode(Action::Register(ext), op::REGISTER).1,
        words(&[4096, 0x1000, 1, 41])
    );
    let bad = Handle::new(Service::Afe, 41).unwrap();
    for action in [
        Action::Register(External { handle: bad, ..ext }),
        Action::Unmap(bad),
    ] {
        assert_eq!(request(action).encode(&mut [0; 24]), Err(Error::Handle));
    }
}
#[test]
fn legacy_and_multistage_sessions() {
    let one = Stage {
        topology: 100,
        island: true,
    };
    let two = Stage {
        topology: 200,
        island: false,
    };
    assert_eq!(
        encode(Action::Open(Open::Wakeup), op::OPEN).1,
        words(&[2, 16_000])
    );
    assert_eq!(
        encode(Action::Open(Open::Topology(77)), op::OPEN_V2).1,
        words(&[77])
    );
    assert_eq!(
        encode(Action::Open(Open::Stages(&[one, two])), op::OPEN_V3).1,
        words(&[2, 100, 1, 200, 0])
    );
    for stages in [&[][..], &[one, one, one]] {
        assert_eq!(
            request(Action::Open(Open::Stages(stages))).encode(&mut [0; 64]),
            Err(Error::Length)
        );
    }
    for (action, opcode) in [
        (Action::Close, op::CLOSE),
        (Action::Start, op::START),
        (Action::Stop, op::STOP),
        (Action::EndBuffer, op::END_BUFFER),
        (Action::Deregister, op::DEREGISTER),
    ] {
        let (c, b) = encode(action, opcode);
        assert_eq!(c.reply, Reply::Basic);
        assert_eq!(c.destination, 0x505);
        assert_eq!(b.len(), 0);
    }
}
#[test]
fn inline_and_external_layouts() {
    for (layout, opcode) in [
        (Layout::V1, op::SET),
        (Layout::V2, op::SET_V2),
        (Layout::V3, op::SET_V3),
    ] {
        let p = Record {
            id: PORT,
            property: Property::Connection(id::ADM_PORT, true),
        };
        let mut params = [0; 24];
        let n = p.encode(layout, &mut params).unwrap();
        let packed = &params[..n];
        let mut expected = if layout == Layout::V3 {
            words(&[0, 0, 0, 24, id::FRAMEWORK, 0, id::PORT, 8])
        } else {
            words(&[20, 0, 0, 0, id::FRAMEWORK, id::PORT, 8])
        };
        expected.extend(words(&[1, 0x0001_adcb]));
        for v in [Value::One(p), Value::Packed(packed)] {
            assert_eq!(encode(Action::Set(layout, v), opcode).1, expected);
        }
        assert_eq!(
            encode(Action::Set(layout, Value::External(mapping())), opcode).1,
            if layout == Layout::V3 {
                words(&[0x1000, 1, 41, 4096])
            } else {
                words(&[4096, 0x1000, 1, 41])
            }
        );
        for size in 0..n {
            assert!(layout.validate(&packed[..size]).is_err());
        }
        assert!(layout.validate(&packed.repeat(2)).is_ok());
    }
}
#[test]
fn v2_supports_large_models_without_instance() {
    let mut bytes = vec![0u8; 12 + 65_536];
    assert_eq!(
        Layout::V1.prefix(PORT, 65_536, &mut bytes),
        Err(Error::Length)
    );
    assert_eq!(Layout::V2.prefix(PORT, 65_536, &mut bytes), Ok(12));
    assert_eq!(Layout::V1.validate(&bytes), Err(Error::Field));
    assert_eq!(Layout::V2.parse(&bytes).unwrap().0.data.len(), 65_536);
    let id = Id {
        instance: 42,
        ..PORT
    };
    assert_eq!(Layout::V2.prefix(id, 0, &mut bytes), Err(Error::Version));
    assert_eq!(Layout::V3.prefix(id, 0, &mut bytes), Ok(16));
    let (p, tail) = Layout::V3.parse(&bytes).unwrap();
    assert_eq!(p.id, id);
    assert_eq!(tail.len(), bytes.len() - 16);
    bytes[6] = 1;
    assert_eq!(Layout::V3.validate(&bytes), Err(Error::Field));
}
#[test]
fn get_parameter_matches_id_length_and_status() {
    for (layout, opcode, reply) in [
        (Layout::V2, op::GET_V2, op::GET_V2_RSP),
        (Layout::V3, op::GET_V3, op::GET_V3_RSP),
    ] {
        let get = Get {
            layout,
            id: PORT,
            max_bytes: 4,
        };
        let (cmd, b) = encode(Action::Get(get), opcode);
        assert_eq!(cmd.reply, Reply::Service(reply));
        assert_eq!(&b[..12], &[0; 12]);
        let mut rsp = b[8..].to_vec();
        rsp.extend_from_slice(&[1, 2, 3, 4]);
        assert_eq!(get.response(&rsp), Ok(Ok(&[1, 2, 3, 4][..])));
        for n in 0..rsp.len() {
            assert!(get.response(&rsp[..n]).is_err());
        }
        assert_eq!(
            Get {
                max_bytes: 3,
                ..get
            }
            .response(&rsp),
            Err(Error::Length)
        );
        rsp.push(0);
        assert_eq!(get.response(&rsp), Err(Error::Length));
        rsp.pop();
        rsp[4] ^= 1;
        assert_eq!(get.response(&rsp), Err(Error::Field));
        assert_eq!(get.response(&[7, 0, 0, 0]), Ok(Err(7)));
    }
    let bad = Get {
        layout: Layout::V1,
        id: PORT,
        max_bytes: 4,
    };
    assert_eq!(
        request(Action::Get(bad)).encode(&mut [0; 36]),
        Err(Error::Version)
    );
}
#[test]
fn mode_thresholds_and_lab() {
    assert_eq!(prop(Property::Endpoint(8, 9)), words(&[1, 8, 9]));
    assert_eq!(
        prop(Property::Operation(Mode::Keyword, false)),
        words(&[1, 1])
    );
    assert_eq!(
        prop(Property::Operation(Mode::Verification, true)),
        words(&[1, 7])
    );
    assert_eq!(prop(Property::Gain(0x180)), words(&[1, 0x180]));
    assert_eq!(prop(Property::Poll(false)), words(&[1, 0]));
    assert_eq!(prop(Property::Timestamp(true)), words(&[1, 1]));
    assert_eq!(prop(Property::EventType(true, 4)), words(&[1, 1, 4]));
    assert_eq!(prop(Property::LabEnable(true)), words(&[1]));
    assert_eq!(prop(Property::LabConfig(40)), words(&[1, 40]));
    assert_eq!(
        prop(Property::LabChannels(&[255, 0, 1])),
        words(&[1, 3, 0x0001_00ff])
    );
    assert_eq!(prop(Property::Custom(&[])).len(), 0);
}
#[test]
fn variable_confidence_and_channel_limits() {
    assert_eq!(prop(Property::Confidence(&[44, 55, 66])), [3, 44, 55, 66]);
    assert_eq!(
        prop(Property::Confidence(&[44, 55, 66, 77])),
        [4, 44, 55, 66, 77, 0, 0, 0]
    );
    assert_eq!(
        prop(Property::MultiConfidence(7, &[33, 255])),
        words(&[7, 2, 33, 255])
    );
    for property in [
        Property::Confidence(&[]),
        Property::Confidence(&[0; 21]),
        Property::MultiConfidence(0, &[1]),
        Property::MultiConfidence(2, &[4; 9]),
        Property::LabChannels(&[9]),
        Property::LabChannels(&[]),
    ] {
        assert!(
            Record { id: PORT, property }
                .encode(Layout::V2, &mut [0; 100])
                .is_err()
        );
    }
}
#[test]
fn media_formats_and_channel_order() {
    let m = Media::standard(16_000, 16, 1).unwrap();
    assert_eq!(
        prop(Property::Media(m)),
        words(&[2, 16_000, 0x0010_0001, 3, 0])
    );
    let m = Media::standard(48_000, 24, 4).unwrap();
    assert_eq!(
        prop(Property::MediaV2(m)),
        words(&[1, 48_000, 0x0004_0018, 0x0504_0201])
    );
    let m = Media::standard(48_000, 16, 9).unwrap();
    assert_eq!(m.check(false), Err(Error::Channel));
    assert_eq!(
        &prop(Property::MediaV2(m))[12..],
        &[1, 2, 3, 4, 5, 6, 8, 9, 7, 0, 0, 0]
    );
    assert!(Media::standard(1, 16, 1).is_err());
    assert!(Media::standard(16_000, 16, 10).is_err());
}
#[test]
fn detection_event_payload_extents() {
    for (opcode, b) in [
        (op::DETECTION, vec![2, 1, 1, 2, 77]),
        (op::DETECTION_V2, vec![2, 1, 77]),
        (op::DETECTION_V3, vec![1, 0, 0, 0, 2, 0, 0, 0, 2, 1, 77]),
        (op::GENERIC, vec![2, 0, 1, 0, 77]),
    ] {
        let d = Detection::parse(opcode, &b).unwrap();
        assert_eq!(d.status, Status::Detected);
        assert_eq!(
            d.timestamp,
            (opcode == op::DETECTION_V3).then_some(0x2_0000_0001)
        );
        assert_eq!(d.generic, opcode == op::GENERIC);
        assert_eq!(d.data, &[77]);
        for n in 0..b.len() {
            assert!(Event::parse(opcode, &b[..n]).is_err());
        }
    }
    let mut generic = vec![0, 1, 1, 1];
    generic.extend([99; 260]);
    let d = Detection::parse(op::GENERIC, &generic).unwrap();
    assert_eq!(d.status, Status::Other(256));
    assert_eq!(d.data.len(), 257);
    assert_eq!(Event::parse(55, &[]), Ok(None));
    assert_eq!(
        Event::parse(op::STATUS, &[2]),
        Ok(Some(Event::Status(&[2])))
    );
}
#[test]
fn read_completion_checks_the_entire_extent() {
    let mut b = words(&[0, 0x1000, 1, 41, 4032, 64]);
    let d = ReadDone::parse(&b).unwrap();
    assert_eq!(d.check(mapping()), Ok(()));
    assert_eq!(d.timestamp, None);
    b.extend(words(&[42, 1, 0x8000_0000]));
    for n in 0..36 {
        if n != 24 {
            assert!(ReadDone::parse(&b[..n]).is_err());
        }
    }
    let d = ReadDone::parse(&b).unwrap();
    assert_eq!(d.timestamp, Some(0x1_0000_002a));
    assert_eq!(Event::parse(op::READ_DONE, &b), Ok(Some(Event::Read(d))));
    assert_eq!(
        ReadDone { offset: 65, ..d }.check(mapping()),
        Err(Error::Length)
    );
    assert_eq!(
        ReadDone {
            offset: u32::MAX,
            ..d
        }
        .check(mapping()),
        Err(Error::Length)
    );
    assert_eq!(
        ReadDone { handle: 0, ..d }.check(mapping()),
        Err(Error::Handle)
    );
    assert_eq!(
        ReadDone { address: 4096, ..d }.check(mapping()),
        Err(Error::Address)
    );
}
