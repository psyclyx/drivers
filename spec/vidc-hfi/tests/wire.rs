//! Literal command and completion captures assembled from wire layouts.
use proptest::prelude::*;
use vidc_hfi::{
    Action, Address, Buffer, Cache, Codec, Command, Domain, Error, Event, EventId, Flags, Flush,
    Frame, Message, MessageId, Opcode, Packet, Payload, Picture, Region, Registration,
    Requirements, Sequence, Status,
    extra::{self, Record},
    property as p,
    ring::Ring,
};

fn command(c: Command<'_>, expected: &[u32]) {
    let mut dst = [0x1234; 256];
    let words = c.write(&mut dst).unwrap().words();
    assert_eq!(words, expected);
    assert!(Opcode::from_raw(words[1]).is_some());
    assert_eq!(Packet::parse(words).unwrap().data(), &expected[2..]);
    let mut short = [u32::MAX; 256];
    assert_eq!(c.write(&mut short[..expected.len() - 1]), Err(Error::Space));
    assert_eq!(short, [u32::MAX; 256]);
}
#[test]
fn system_commands() {
    command(Command::Init, &[12, 0x1_0001, 1]);
    command(Command::Collapse, &[8, 0x1_0002]);
    command(Command::Ping(77), &[12, 0x21_0002, 77]);
    command(
        Command::SystemSet {
            key: p::SYS_DEBUG_CONFIG,
            value: &[0x18, 1],
        },
        &[28, 0x1_0005, 1, 1, 0x18, 1, 0],
    );
    command(
        Command::SystemSet {
            key: p::SYS_CONFIG_COVERAGE,
            value: &[7],
        },
        &[20, 0x1_0005, 1, 7, 7],
    );
    command(
        Command::SystemGet(p::SYS_IMAGE_VERSION),
        &[16, 0x1_0006, 1, 6],
    );
    command(
        Command::RegisterCache {
            handle: 4,
            entries: &[Cache { id: 1, size: 256 }, Cache { id: 2, size: 64 }],
        },
        &[36, 0x1_0003, 4, 2, 2, 1, 256, 2, 64],
    );
    command(Command::ReleaseCache(4), &[16, 0x1_0004, 2, 4]);
}
#[test]
fn session_commands() {
    command(
        Command::Open {
            sid: 9,
            domain: Domain::Encoder,
            codec: Codec::Hevc,
        },
        &[20, 0x1_0007, 9, 1, 0x2000],
    );
    command(
        Command::Set {
            sid: 9,
            key: p::PARAM_FRAME_SIZE,
            value: &[1, 640, 480],
        },
        &[32, 0x1_1001, 9, 1, 0x1001, 1, 640, 480],
    );
    command(
        Command::Get {
            sid: 9,
            key: p::CONFIG_BUFFER_REQUIREMENTS,
        },
        &[20, 0x21_1009, 9, 1, 0x20_2001],
    );
    command(
        Command::Flush {
            sid: 9,
            queues: Flush::All,
        },
        &[16, 0x21_1008, 9, 0x100_0004],
    );
    for (a, code) in [
        (Action::Start, 0x21_1002),
        (Action::Continue, 0x21_100d),
        (Action::Abort, 0x21_0001),
        (Action::End, 0x1_0008),
    ] {
        command(Command::Session { sid: 9, action: a }, &[12, code, 9]);
    }
}
#[test]
fn memory_registration() {
    let reg = Registration {
        kind: Buffer::Scratch,
        bytes: 4096,
        extra_bytes: 0,
        addresses: &[
            Address {
                data: 4096,
                extra: 0,
            },
            Address {
                data: 8192,
                extra: 0,
            },
        ],
    };
    command(
        Command::Register {
            sid: 8,
            registration: reg,
        },
        &[40, 0x1_1002, 8, 6, 4096, 0, 4096, 2, 4096, 8192],
    );
    let out = Registration {
        kind: Buffer::Output2,
        addresses: &[Address {
            data: 4096,
            extra: 0x4000,
        }],
        extra_bytes: 80,
        ..reg
    };
    command(
        Command::Unregister {
            sid: 8,
            registration: out,
            response: true,
        },
        &[40, 0x21_100b, 8, 3, 4096, 80, 1, 1, 4096, 0x4000],
    );
    for invalid in [
        Registration {
            addresses: &[],
            ..reg
        },
        Registration {
            kind: Buffer::Input,
            ..out
        },
        Registration {
            extra_bytes: 0,
            ..out
        },
        Registration {
            bytes: u32::MAX,
            ..out
        },
    ] {
        let mut dst = [5; 20];
        assert_eq!(
            Command::Register {
                sid: 8,
                registration: invalid
            }
            .write(&mut dst),
            Err(Error::Value)
        );
        assert_eq!(dst, [5; 20]);
    }
}
fn frame() -> Frame {
    Frame {
        data: Region {
            addr: 0x8000,
            len: 0x400,
        },
        extra: Region {
            addr: 0x4000,
            len: 0x80,
        },
        offset: 6,
        filled: 400,
        flags: Flags::EOS | Flags::END,
        time: (8 << 32) | 0x2a,
        tag: 66,
    }
}
#[test]
fn input_layouts_and_output() {
    let f = frame();
    let decoder = Frame {
        extra: Region::default(),
        ..f
    };
    command(
        Command::Empty {
            sid: 1,
            domain: Domain::Decoder,
            frame: decoder,
        },
        &[
            60, 0x21_1004, 1, 8, 42, 17, 255, 255, 6, 1024, 400, 66, 0x8000, 0, 0,
        ],
    );
    command(
        Command::Empty {
            sid: 1,
            domain: Domain::Encoder,
            frame: f,
        },
        &[
            64, 0x21_1004, 1, 0, 8, 42, 17, 255, 255, 1024, 400, 6, 66, 0x8000, 0x4000, 128,
        ],
    );
    command(
        Command::Fill {
            sid: 1,
            secondary: true,
            frame: f,
        },
        &[44, 0x21_1005, 1, 1, 6, 1024, 400, 66, 0x8000, 0x4000, 128],
    );
    assert_eq!(
        Command::Empty {
            sid: 1,
            domain: Domain::Decoder,
            frame: f
        }
        .write(&mut [0; 20]),
        Err(Error::Value)
    );
    assert!(!Frame { offset: 625, ..f }.valid());
}
#[test]
fn acknowledgements() {
    let m = Message::parse(&[12, 0x22_0002, 42]).unwrap();
    assert_eq!(
        (m.id, m.sid, m.payload),
        (MessageId::Ping, None, Payload::Cookie(42))
    );
    let m = Message::parse(&[16, 0x22_1002, 1, 0x1006]).unwrap();
    assert_eq!(
        (m.id, m.sid, m.status),
        (
            MessageId::Start,
            Some(1),
            Status::SESSION_INCORRECT_STATE_OPERATION
        )
    );
    assert_eq!(
        Message::parse(&[20, 0x22_1006, 9, 0, 0x100_0002])
            .unwrap()
            .payload,
        Payload::Flushed(Flush::Output)
    );
    assert_eq!(
        Message::parse(&[24, 0x22_100c, 9, 0, 1, 4096])
            .unwrap()
            .payload,
        Payload::Released(1, &[4096])
    );
    assert_eq!(
        Message::parse(&[24, 0x22_100c, 9, 0, 2, 4096]),
        Err(Error::Length)
    );
    let m = Message::parse(&[28, 0x2_1001, 0, 1, 0x11, 19, 0]).unwrap();
    assert_eq!(
        (m.status, m.sid, m.payload),
        (
            Status::SYS_NOC_ERROR,
            None,
            Payload::Event(Event::Error(EventId::Fatal, 19))
        )
    );
    assert!(m.status.system());
}
#[test]
fn firmware_image_and_diagnostics() {
    let mut version = [0; 36];
    version[..5].copy_from_slice(&[144, 0x2_000a, 1, 6, 0x3433_3231]);
    let Payload::Properties(props) = Message::parse(&version).unwrap().payload else {
        panic!()
    };
    assert_eq!(&props.version().unwrap()[..5], b"1234\0");
    let Payload::Report(r) = Message::parse(&[32, 0x2_0004, 2, 5, 0, 123, 0x6463_6261, 0x6665])
        .unwrap()
        .payload
    else {
        panic!()
    };
    assert_eq!((r.time, r.kind), (123, Some(2)));
    assert_eq!(r.bytes().collect::<Vec<_>>(), b"abcde");
    let Payload::Report(r) = Message::parse(&[24, 0x2_0009, 1, 2, 0, 0x41])
        .unwrap()
        .payload
    else {
        panic!()
    };
    assert_eq!(r.bytes().next(), Some(65));
    // The last word of a text is not there if it is not whole.
    for bytes in [25, 27] {
        let words = [bytes, 0x2_0009, 5, 2, 0, 0x6463_6261];
        let Payload::Report(r) = Message::parse(&words).unwrap().payload else {
            panic!()
        };
        assert_eq!(r.bytes().collect::<Vec<_>>(), b"abcd");
    }
}
#[test]
fn frame_completions() {
    let mut extended = [0; 28];
    extended[0] = 112;
    extended[1] = 0x22_1008;
    extended[4] = 1;
    extended[25..].copy_from_slice(&[1, 47, 19]);
    let Payload::Fill(d) = Message::parse(&extended).unwrap().payload else {
        panic!()
    };
    assert_eq!(d.compression.unwrap().ratio, 47);
    extended[0] = 104;
    extended[13] = 1;
    assert_eq!(Message::parse(&extended[..26]), Err(Error::Length));
    let Payload::Empty(v) = Message::parse(&[
        80, 0x22_1007, 3, 0, 7, 9, 11, 0x1000, 0x2000, 1, 5, 3, 4, 5, 6, 7, 8, 9, 100, 0,
    ])
    .unwrap()
    .payload
    else {
        panic!()
    };
    assert_eq!(
        (
            v.offset,
            v.filled,
            v.tag,
            v.index,
            v.histogram[6],
            v.complexity
        ),
        (7, 9, 11, 5, 9, 100)
    );
    let mut a = [
        84, 0x22_1008, 3, 5, 6, 0, 32, 0, 0, 1, 10, 200, 90, 18, 22, 8, 0x1000, 0x2000, 1, 30, 400,
    ];
    let Payload::Fill(e) = Message::parse(&a).unwrap().payload else {
        panic!()
    };
    assert_eq!(
        (e.domain, e.flags, e.time, e.input, e.picture, e.tag),
        (
            Domain::Encoder,
            Flags::SYNC,
            (5 << 32) | 6,
            [18, 0],
            Picture::Idr as u32,
            22
        )
    );
    assert_eq!(e.compression.unwrap().ratio, 30);
    a[0] = 76;
    assert_eq!(Message::parse(&a[..19]), Err(Error::Length));
    let Payload::Fill(d) = Message::parse(&[
        104, 0x22_1008, 4, 1, 0, 0, 0, 11, 512, 0, 0, 0, 1000, 100, 7, 16, 12, 4, 6, 12, 14, 333,
        4, 500, 888, 0,
    ])
    .unwrap()
    .payload
    else {
        panic!()
    };
    assert_eq!(
        (
            d.domain,
            d.flags,
            d.stream,
            d.input,
            d.origin,
            d.size,
            d.address.extra
        ),
        (
            Domain::Decoder,
            Flags::READ_ONLY,
            1,
            [12, 14],
            [4, 6],
            [16, 12],
            888
        )
    );
}
#[test]
fn buffer_list() {
    let msg = [
        84, 0x22_1009, 3, 1, 0x20_2001, 1, 16, 32, 4, 3, 1, 0, 4, 8, 4096, 8192, 2, 1, 3, 1, 64,
    ];
    let Payload::Properties(props) = Message::parse(&msg).unwrap().payload else {
        panic!()
    };
    let mut iter = props.requirements().unwrap().entries();
    assert_eq!(iter.next().unwrap().count(), 4);
    let req = iter.next().unwrap();
    assert_eq!(
        (
            req.kind,
            req.count(),
            req.bytes,
            req.region,
            req.contiguous,
            req.alignment
        ),
        (Buffer::Scratch2, 3, 4096, 8192, true, 64)
    );
    assert!(iter.next().is_none());
    let mut bad = msg;
    bad[13] = 1;
    assert_eq!(Requirements::parse(&bad[5..]), Err(Error::Duplicate));
    assert_eq!(Requirements::parse(&bad[6..]), Err(Error::Length));
}
#[test]
fn sequence_and_reference_events() {
    let msg = [
        80, 0x2_1001, 3, 0x100_0003, 0x100_0002, 3, 0x1001, 2, 720, 480, 0x100_3007, 2, 0x2_0002,
        0x120_300e, 8, 4, 8, 2, 6, 0,
    ];
    let mut msg = msg;
    msg[0] = 76;
    let Payload::Event(Event::Sequence(seq)) = Message::parse(&msg[..19]).unwrap().payload else {
        panic!()
    };
    assert!(!seq.sufficient);
    assert_eq!(
        (seq.size, seq.depth, seq.dpb.unwrap().minimum),
        (Some([720, 480]), Some([10, 10]), 6)
    );
    assert_eq!(
        Sequence::parse(msg[4], 2, &[0x1005, 1, 2, 0x1005, 1, 2]),
        Err(Error::Duplicate)
    );
    assert_eq!(
        Sequence::parse(msg[4], 1, &[0x1001, 2, 720]),
        Err(Error::Length)
    );
    assert_eq!(Sequence::parse(msg[4], 1, &[0xdead]), Err(Error::Unknown));
    assert_eq!(
        Message::parse(&[36, 0x2_1001, 3, 0x100_0006, 0, 0, 200, 300, 55])
            .unwrap()
            .payload,
        Payload::Event(Event::Reference(
            Address {
                data: 200,
                extra: 300
            },
            55
        ))
    );
}
#[test]
fn split_wrap_and_gap() {
    let q = Ring::new(9, 7, 7).unwrap();
    let plan = q.push(32).unwrap();
    assert_eq!((plan.first, plan.second, plan.next), (2, 6, 6));
    assert_eq!(q.push(36), Err(Error::Space));
    let q = Ring::new(9, 7, plan.next).unwrap();
    assert_eq!(q.free(), 0);
    assert_eq!(q.pop(32), Ok(plan));
    assert_eq!(q.pop(36), Err(Error::Length));
    assert_eq!(q.pop(7), Err(Error::Length));
    assert_eq!(Ring::new(9, 9, 0), Err(Error::Ring));
}
#[test]
fn metadata_termination() {
    let data = Record {
        version: 1,
        port: 2,
        kind: extra::STREAM_USERDATA,
        data: b"abc",
    };
    let mut dst = [255; 56];
    let n = data.write(&mut dst).unwrap();
    assert_eq!(n, 24);
    assert_eq!(dst[n - 1], 0);
    assert_eq!(
        extra::records(&dst).collect::<Vec<_>>(),
        [Ok(data), Err(Error::Length)]
    );
    Record::end().write(&mut dst[n..]).unwrap();
    assert_eq!(extra::records(&dst).collect::<Vec<_>>(), [Ok(data)]);
    dst[16] = 5;
    assert_eq!(extra::records(&dst).next(), Some(Err(Error::Length)));
}
proptest! {
    #[test]
    fn arbitrary_traces(words in proptest::collection::vec(any::<u32>(),2..90),i in 0usize..7){
        let mut w=words;
        w[0]=4*w.len() as u32;
        w[1]=[0x22_1007,0x22_1008,0x2_1001,0x22_1009,0x2_0004,0x2_0009,0x2_0001][i];
        if let Ok(m)=Message::parse(&w){prop_assert_eq!(m.id as u32,w[1]);}
        if let Ok(v)=Requirements::parse(&w[2..]){prop_assert_eq!(v.entries().count()*8+2,w.len());}
    }
    #[test]
    fn ring_matches_linear_distance(cap in 3u32..800_000,r in any::<u32>(),w in any::<u32>(),n in 2u32..3073){
        let (r,w)=(r%cap,w%cap);
        let q=Ring::new(cap,r,w).unwrap();
        let linear=(cap+w-r)%cap;
        prop_assert_eq!(q.used(),linear);
        prop_assert_eq!(q.pop(4*n).is_ok(),n<=linear);
        prop_assert_eq!(q.push(4*n).is_ok(),linear+n<cap);
        if let Ok(t)=q.push(4*n){prop_assert_eq!(t.next,(w+n)%cap);}
    }
    #[test]
    fn record_round_trip(value in proptest::collection::vec(any::<u8>(),0..100)){
        let record=Record{version:1,port:1,kind:42,data:&value};
        let mut dst=[0;160];
        let n=record.write(&mut dst).unwrap();
        Record::end().write(&mut dst[n..]).unwrap();
        prop_assert_eq!(extra::records(&dst).collect::<Vec<_>>(),vec![Ok(record)]);
    }
    #[test]
    fn opaque_session_values(data in proptest::collection::vec(any::<u32>(),0..280)){
        let mut dst=[0;256];
        let c=Command::Set{sid:1,key:99,value:&data};
        let pkt=c.write(&mut dst);
        prop_assert_eq!(pkt.is_ok(),data.len()<=251);
        if let Ok(packet)=pkt{prop_assert_eq!(&packet.data()[3..],&data);}
    }
}
/// The first event of VIDEO.VE.6.0 on SM4350, for a clip of 128 by 128.
#[test]
fn sequence_without_a_buffer_type() {
    let words = [
        0x1001, 2, 0x80, 0x80, 0x1005, 0x20, 4, 0x100_3007, 2, 0, 0x100_3009, 1, 0x100_300a, 0,
        0x120_4004, 1, 0x20_2001, 0, 0, 0, 0x10, 0, 0, 0, 0, 0x700_000e, 0x1c, 0, 0, 0, 0, 0x80,
        0x80, 0x120_300e, 0, 1, 0xe, 0, 0x10, 0,
    ];
    let seq = vidc_hfi::Sequence::parse(0x100_0002, 9, &words).unwrap();
    assert!(!seq.sufficient);
    assert_eq!(seq.size, Some([128, 128]));
    assert_eq!(seq.profile, Some([0x20, 4]));
    assert_eq!(seq.requirements, None);
    assert_eq!(seq.crop, Some([0, 0, 128, 128]));
    let dpb = seq.dpb.unwrap();
    assert_eq!((dpb.references, dpb.buffering, dpb.minimum), (1, 14, 16));
}
/// A picture that VIDEO.VE.6.0 on SM4350 gives back unused. Fields that it does
/// not set still hold parts of an earlier event.
#[test]
fn unused_picture_with_stale_fields() {
    let mut words = [
        0x68,
        0x22_1008,
        1,
        0,
        0x100_0002,
        0,
        0,
        0,
        0,
        0,
        0,
        0x20,
        0xa000,
        0,
        0,
        0,
        0x100_3009,
        1,
        0x100_300a,
        0,
        0,
        0,
        0,
        0xa116_2000,
        0,
        0,
    ];
    for view in [0x100_0002, 1] {
        words[4] = view;
        let Payload::Fill(done) = Message::parse(&words).unwrap().payload else {
            panic!("a picture");
        };
        assert_eq!((done.stream, done.filled, done.tag), (0, 0, 0));
        assert_eq!(done.address.data, 0xa116_2000);
        assert_eq!(done.compression, None);
    }
    // With a picture in it the statistics have to be there.
    words[13] = 0x6000;
    assert_eq!(Message::parse(&words).unwrap_err(), Error::Length);
}
