//! Second-generation messages against literal words and generated fields.
use proptest::prelude::*;
use vidc_hfi::{
    Error,
    gen2::{
        Buffer, Class, Content, Crop, Kind, Message, Payload, Port, Request, Sequence, Writer,
        firmware, host,
        id::{buffer_firmware, command, information, mode, property as p, session_error},
    },
};

fn message(session: u32, id: u32, packets: &[&[u32]]) -> Vec<u32> {
    let mut words = vec![0, session, id, 0, 0, 0, 0, packets.len() as u32];
    for packet in packets {
        words.extend_from_slice(packet);
    }
    words[0] = words.len() as u32 * 4;
    words
}

#[test]
fn system_init() {
    // linux: hfi_packet_sys_init, one header with the UBWC setup behind it.
    let mut scratch = [0xaaaa_aaaa; 64];
    let mut w = Writer::new(&mut scratch, 0, 7, 20).unwrap();
    let flags = host::RESPONSE | host::INTERRUPT | host::KEEP;
    assert_eq!(
        w.push(Request::command(
            command::INIT,
            flags,
            Port::None,
            Payload::Word(1)
        )),
        Ok(20)
    );
    assert_eq!(
        w.push(Request::set(p::UBWC_HBB, Port::None, Payload::Word(16))),
        Ok(21)
    );
    assert_eq!(w.next(), 22);
    assert_eq!(
        w.words(),
        message(
            0,
            7,
            &[
                &[36, 0x0100_0001, 7, 1, 0, 20, 0, 0, 1],
                &[36, 0x0300_0005, 0, 1, 0, 21, 0, 0, 16],
            ]
        )
    );
}

#[test]
fn payload_forms() {
    let list = [mode::PROPERTY, p::NO_OUTPUT, p::DPB_LIST];
    let forms: [(Payload<'_>, u32, &[u32]); 9] = [
        (Payload::None, 0, &[]),
        (Payload::Word(5), 1, &[5]),
        (Payload::Signed(-2), 2, &[0xffff_fffe]),
        (Payload::Long([1, 2]), 3, &[1, 2]),
        (Payload::Fixed(30 << 16), 8, &[30 << 16]),
        (Payload::Enum(3), 9, &[3]),
        (Payload::Packed(0x0780_0438), 10, &[0x0780_0438]),
        (Payload::Words(&list), 11, &list),
        (Payload::Packed64([3, 4]), 13, &[3, 4]),
    ];
    for (payload, tag, data) in forms {
        let mut scratch = [0; 32];
        let mut w = Writer::new(&mut scratch, 1, 2, 3).unwrap();
        w.push(Request::set(p::CODEC, Port::Raw, payload)).unwrap();
        let words = w.words();
        assert_eq!(words[8] as usize, 32 + 4 * data.len());
        assert_eq!(words[11], tag);
        assert_eq!(&words[16..], data);
        let packet = Message::parse(words).unwrap().packets().next().unwrap();
        assert_eq!(packet.port, Port::Raw);
        let content = match data {
            _ if tag == 11 => Content::Words(data),
            [] => Content::None,
            [a] => Content::Word(*a),
            [a, b] => Content::Pair([*a, *b]),
            _ => unreachable!(),
        };
        assert_eq!(packet.content(), Ok(content));
    }
}

#[test]
fn buffer_words() {
    let mut buffer = Buffer::new(Kind::Raw, 4, 0x1_2580_0000, 0x30_0000).payload(64, 0x1000);
    buffer.timestamp = 0x1122_3344_5566_7788;
    buffer.flags = buffer_firmware::READONLY;
    assert_eq!(
        buffer.encode(),
        [
            2,
            4,
            0x2580_0000,
            1,
            0,
            0x30_0000,
            64,
            0x1000,
            0x5566_7788,
            0x1122_3344,
            0x10,
            0,
            0,
            0,
            0,
            0
        ]
    );
    assert_eq!(Buffer::decode(&buffer.encode()), Ok(buffer));
    assert!(buffer.valid());
    assert!(!buffer.payload(0x30_0000, 1).valid());
    assert_eq!(Buffer::decode(&buffer.encode()[..15]), Err(Error::Length));
    let mut other = buffer.encode();
    other[0] = 0x77;
    assert_eq!(Buffer::decode(&other), Err(Error::Unknown));
}

#[test]
fn replies() {
    let words = message(
        3,
        9,
        &[
            &[32, command::STOP, firmware::SUCCESS, 0, 1, 5, 0, 0],
            &[
                32,
                information::PSC_LAST,
                firmware::INFORMATION,
                0,
                2,
                0,
                0,
                0,
            ],
            &[
                36,
                session_error::FATAL,
                firmware::SESSION_ERROR,
                1,
                0,
                0,
                0,
                0,
                8,
            ],
            &[32, 0x0500_0001, firmware::SYSTEM_ERROR, 0, 0, 0, 0, 0],
            &[32, 0x0200_0000, 0, 0, 0, 0, 0, 0],
        ],
    );
    let message = Message::parse(&words).unwrap();
    assert_eq!((message.session(), message.id()), (3, 9));
    let classes: Vec<_> = message.packets().map(|v| v.class()).collect();
    assert_eq!(
        classes,
        [
            Ok(Class::Command),
            Ok(Class::Information),
            Ok(Class::SessionError),
            Ok(Class::SystemError),
            Err(Error::Unknown)
        ]
    );
    let stop = message.packets().next().unwrap();
    assert_eq!((stop.id, stop.flags), (5, 1));
    assert_eq!(stop.buffer(), Ok(None));
    assert_eq!(stop.word(), Err(Error::Value));
}

#[test]
fn malformed() {
    let good = message(1, 1, &[&[36, p::LEVEL, 0, 1, 1, 0, 0, 0, 4]]);
    assert!(Message::parse(&good).is_ok());
    // Message length, packet count, packet size, port and payload tag.
    for (at, value, error) in [
        (0, 64, Error::Length),
        (7, 2, Error::Length),
        (7, 0, Error::Length),
        (8, 28, Error::Length),
        (8, 40, Error::Length),
        (8, 34, Error::Length),
        (12, 3, Error::Value),
    ] {
        let mut words = good.clone();
        words[at] = value;
        assert_eq!(Message::parse(&words), Err(error), "word {at} = {value}");
    }
    let mut tag = good.clone();
    tag[11] = 16;
    let packet = Message::parse(&tag).unwrap().packets().next().unwrap();
    assert_eq!(packet.content(), Err(Error::Value));
    // A scalar tag without its word.
    let short = message(1, 1, &[&[32, p::LEVEL, 0, 1, 1, 0, 0, 0]]);
    let packet = Message::parse(&short).unwrap().packets().next().unwrap();
    assert_eq!(packet.word(), Err(Error::Length));
    assert_eq!(Message::parse(&good[..7]), Err(Error::Length));
}

#[test]
fn short_scratch() {
    let mut small = [0; 7];
    assert!(Writer::new(&mut small, 0, 0, 0).is_err());
    let mut scratch = [0; 20];
    let mut w = Writer::new(&mut scratch, 1, 2, 3).unwrap();
    w.push(Request::set(p::CODEC, Port::None, Payload::Word(1)))
        .unwrap();
    let before = w.words().to_vec();
    assert_eq!(
        w.push(Request::set(p::CODEC, Port::None, Payload::None)),
        Err(Error::Space)
    );
    assert_eq!(w.words(), before);
    assert_eq!(w.next(), 4);
}

#[test]
fn sequence_rejects_an_empty_picture() {
    let words = message(
        1,
        1,
        &[&[36, p::BITSTREAM_RESOLUTION, 0, 10, 1, 0, 0, 0, 1080]],
    );
    let packet = Message::parse(&words).unwrap().packets().next().unwrap();
    let mut s = Sequence::default();
    assert_eq!(s.apply(&packet), Err(Error::Value));
    assert_eq!(s, Sequence::default());
}

const FIELDS: [u32; 13] = [
    p::BITSTREAM_RESOLUTION,
    p::CROP_OFFSETS,
    p::LUMA_CHROMA_BIT_DEPTH,
    p::CODED_FRAMES,
    p::FW_MIN_OUTPUT_COUNT,
    p::PIC_ORDER_CNT_TYPE,
    p::PROFILE,
    p::LEVEL,
    p::TIER,
    p::SIGNAL_COLOR_INFO,
    p::MAX_NUM_REORDER_FRAMES,
    p::AV1_FILM_GRAIN_PRESENT,
    p::AV1_SUPER_BLOCK_ENABLED,
];

proptest! {
    /// Whatever the host announces reads back as the same sequence.
    #[test]
    fn sequence_round_trip(
        size in any::<[u16; 2]>().prop_filter("empty", |v| v[0] != 0 && v[1] != 0),
        crop in any::<[u16; 4]>(),
        depth in any::<[u16; 2]>(),
        rest in any::<[u32; 10]>(),
    ) {
        let sent = Sequence {
            width: size[0],
            height: size[1],
            crop: Crop { left: crop[0], top: crop[1], right: crop[2], bottom: crop[3] },
            luma: depth[0],
            chroma: depth[1],
            coded_frames: rest[0],
            outputs: rest[1],
            order: rest[2],
            profile: rest[3],
            level: rest[4],
            tier: rest[5],
            color: rest[6],
            reorder: rest[7],
            film_grain: rest[8],
            super_block: rest[9],
        };
        let mut scratch = [0; 256];
        let mut w = Writer::new(&mut scratch, 1, 0, 0).unwrap();
        for code in FIELDS {
            w.push(Request::set(code, Port::Raw, sent.value(code).unwrap())).unwrap();
        }
        let mut seen = Sequence::default();
        for packet in Message::parse(w.words()).unwrap().packets() {
            prop_assert_eq!(seen.apply(&packet), Ok(true));
        }
        prop_assert_eq!(seen, sent);
    }

    /// Arbitrary words never yield a packet outside the message.
    #[test]
    fn arbitrary_messages(mut words in prop::collection::vec(any::<u32>(), 8..64), count in 0u32..4, sizes in prop::collection::vec(0u32..20, 4)) {
        words[0] = words.len() as u32 * 4;
        words[7] = count;
        let mut at = 8;
        for size in sizes {
            if at + 4 >= words.len() { break }
            words[at] = size * 4;
            words[at + 4] %= 4;
            at += size as usize;
        }
        if let Ok(message) = Message::parse(&words) {
            prop_assert_eq!(message.packets().count() as u32, count);
            for packet in message.packets() {
                let _ = (packet.class(), packet.content(), packet.buffer());
                let _ = Sequence::default().apply(&packet);
            }
        }
    }
}
