//! Message layouts against the C structures of the references.
use audioreach::{
    Command, Encoded, Error, Reply,
    apm::{
        self, CloseAll, Configure, Event, Handle, Manage, Map, Operation, Region, Satellite, State,
        Subscribe, Unmap, Watermarks,
    },
    data::{self, Buffer, End, Flags, Notice, Position, Read, Reformat, Write},
    media::{Channels, Flac, Format, Opus, Pcm},
    param::{AudioIf, Circular, CodecDma, I2s, Parameter, Setting, id, key},
    prm::{self, Clock, Core, EarPa, Outcome, Resource, Vote},
};
use proptest::prelude::*;

fn encode(c: &impl Command) -> Result<(Encoded, Vec<u8>), Error> {
    let mut out = vec![0xaa; 1024];
    let e = c.encode(&mut out)?;
    // Every shorter buffer fails without a panic.
    for n in 0..e.len {
        assert_eq!(c.encode(&mut out[..n]), Err(Error::Space));
    }
    let mut exact = vec![0; e.len];
    assert_eq!(c.encode(&mut exact), Ok(e));
    Ok((e, exact))
}
fn words(b: &[u8]) -> Vec<u32> {
    assert!(b.len().is_multiple_of(4));
    b.as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect()
}
fn set(value: Parameter<'_>) -> Vec<u32> {
    let settings = [Setting::new(0x6005, value)];
    let (e, b) = encode(&Configure {
        destination: 1,
        settings: &settings,
    })
    .unwrap();
    assert_eq!((e.destination, e.opcode), (1, apm::APM_CMD_SET_CFG));
    let w = words(&b);
    assert_eq!(w[..3], [0; 3]);
    assert_eq!(w[3] as usize, b.len() - 16);
    assert_eq!((w[4], w[5], w[7]), (0x6005, value.key(), 0));
    assert_eq!(w[6] as usize, b.len() - 32);
    w[8..].to_vec()
}
const STEREO: Pcm = Pcm {
    rate: 48000,
    bits: 16,
    channels: match Channels::standard(2) {
        Ok(c) => c,
        Err(_) => panic!(),
    },
};

#[test]
fn readiness_and_close_all() {
    let (e, b) = encode(&State).unwrap();
    assert_eq!((e.opcode, e.destination, b.len()), (0x0100_1021, 1, 0));
    assert_eq!(e.reply, Reply::Specific(0x0200_1007));
    assert_eq!(State::parse(&[1, 0, 0, 0]), Ok(true));
    assert_eq!(State::parse(&[0; 4]), Ok(false));
    assert_eq!(State::parse(&[0; 3]), Err(Error::Short));
    let (e, b) = encode(&CloseAll).unwrap();
    assert_eq!((e.opcode, e.reply, b.len()), (0x0100_1013, Reply::Basic, 0));
}
#[test]
fn lifecycle_lists_sub_graphs() {
    let c = Manage {
        operation: Operation::Start,
        sub_graphs: &[0x4001, 0x4002],
    };
    let (e, b) = encode(&c).unwrap();
    assert_eq!(e.opcode, 0x0100_1002);
    assert_eq!(
        words(&b),
        [0, 0, 0, 32, 1, 0x0800_1005, 16, 0, 2, 0x4001, 0x4002, 0]
    );
    for bad in [&[][..], &[0], &[1, 0]] {
        let c = Manage {
            sub_graphs: bad,
            ..c
        };
        assert_eq!(encode(&c), Err(Error::Identifier));
    }
}
#[test]
fn memory_maps() {
    let region = Region {
        address: 0x3_8000_1000,
        bytes: 0x2000,
    };
    let map = Map {
        property: 0,
        regions: &[region],
    };
    let (e, b) = encode(&map).unwrap();
    assert_eq!(e.reply, Reply::Specific(0x0200_1001));
    assert_eq!(words(&b), [0x0001_0003, 0, 0x8000_1000, 3, 0x2000]);
    let handle = Handle::parse(&[7, 0, 0, 0]).unwrap();
    assert_eq!(handle.get(), 7);
    assert_eq!(Handle::parse(&[0; 4]), Err(Error::Identifier));
    assert_eq!(words(&encode(&Unmap(handle)).unwrap().1), [7]);
    let far = Satellite {
        master: handle,
        domain: 5,
        map,
    };
    let (e, b) = encode(&far).unwrap();
    assert_eq!(e.opcode, 0x0100_1026);
    assert_eq!(words(&b), [7, 5, 0x0001_0003, 0, 0x8000_1000, 3, 0x2000]);
    for bad in [
        Region { bytes: 0, ..region },
        Region {
            bytes: 100,
            ..region
        },
        Region {
            address: 5,
            ..region
        },
        Region {
            address: !0xfff,
            ..region
        },
    ] {
        let c = Map {
            property: 0,
            regions: &[bad],
        };
        assert_eq!(encode(&c), Err(Error::Range));
    }
    let none = Map {
        property: 0,
        regions: &[],
    };
    assert_eq!(encode(&none), Err(Error::Range));
}
#[test]
fn packet_service_translates_handles_only() {
    let mut b = vec![3, 0, 1, 0, 0, 0, 0, 0, 42, 0, 0, 0, 0, 0, 0, 0, 0, 16, 0, 0];
    let t = apm::translation(apm::APM_CMD_SHARED_MEM_MAP_REGIONS, &b)
        .unwrap()
        .unwrap();
    assert_eq!((t.offset, t.address, t.bytes), (8, 42, 4096));
    b[4] = 0x40;
    let op = apm::APM_CMD_SHARED_MEM_MAP_REGIONS;
    assert_eq!(apm::translation(op, &b), Ok(None));
    assert_eq!(apm::translation(op, &b[..19]), Err(Error::Short));
    assert_eq!(apm::translation(apm::APM_CMD_SET_CFG, &[]), Ok(None));
    let mut far = vec![1, 0, 0, 0, 5, 0, 0, 0];
    b[4] = 0;
    far.extend(&b);
    let t = apm::translation(apm::APM_CMD_SHARED_SATELLITE_MEM_MAP_REGIONS, &far)
        .unwrap()
        .unwrap();
    assert_eq!((t.offset, t.address), (16, 42));
}
#[test]
fn events() {
    let c = Subscribe {
        instance: 0x6001,
        event: 0x0800_1234,
        enable: false,
        config: &[9],
    };
    let (e, b) = encode(&c).unwrap();
    assert_eq!((e.destination, e.opcode), (0x6001, 0x0100_100e));
    assert_eq!(words(&b), [0, 0, 0, 28, 0x6001, 0x0800_1234, 0, 0, 4, 0, 9]);
    let c = Watermarks {
        instance: 0x6001,
        step: 960,
        levels: 4,
    };
    assert_eq!(
        words(&encode(&c).unwrap().1),
        [
            0,
            0,
            0,
            44,
            0x6001,
            0x0800_101c,
            1,
            0,
            20,
            0,
            4,
            960,
            1920,
            2880,
            3840
        ]
    );
    for bad in [
        Watermarks { step: 0, ..c },
        Watermarks { levels: 0, ..c },
        Watermarks {
            step: u32::MAX,
            ..c
        },
    ] {
        assert_eq!(encode(&bad), Err(Error::Range));
    }
    let b = [0x1c, 0x10, 0, 8, 2, 0, 0, 0, 5, 6, 7];
    let e = Event::parse(&b).unwrap();
    assert_eq!((e.id, e.payload), (0x0800_101c, &[5, 6][..]));
    assert_eq!(Event::parse(&b[..9]), Err(Error::Short));
}
#[test]
fn pcm_formats() {
    // apm_sh_module_media_fmt_cmd: Linux sends 36 for two channels.
    assert_eq!(
        set(Parameter::Media(Format::Pcm(STEREO))),
        [
            1,
            0x0900_1000,
            36,
            48000,
            0x0001_0010,
            0x000f_0010,
            0x0002_0001,
            0x0201
        ]
    );
    // payload_pcm_output_format_cfg: 16 bytes and the map, aligned to 4.
    assert_eq!(
        set(Parameter::Output(STEREO, true)),
        [
            1,
            0x0900_1000,
            20,
            0x0001_0010,
            0x000f_0010,
            0x0001_0001,
            0x0002_0000,
            0x0201
        ]
    );
    assert_eq!(
        set(Parameter::Convert(STEREO)),
        [48000, 0x0002_0010, 0x0002_0001]
    );
    assert_eq!(STEREO.frame(), 4);
    for bad in [&[][..], &[0], &[1, 1], &[1, 2, 3, 4, 5, 6, 7, 8, 9]] {
        assert_eq!(Channels::new(bad), Err(Error::Format));
    }
    assert_eq!(Channels::standard(3), Err(Error::Format));
    assert_eq!(Channels::new(&[1, 2]), Channels::standard(2));
}
#[test]
fn endpoints() {
    assert_eq!(
        set(Parameter::Endpoint(48000, 24, 2, 1)),
        [48000, 0x0002_0018, 1, 0]
    );
    assert_eq!(set(Parameter::FrameSize(1)), [1, 0]);
    let i2s = I2s {
        lpaif: 0,
        index: 0,
        line: 1,
        master: true,
    };
    assert_eq!(set(Parameter::I2s(i2s)), [0, 0, 0x0001_0001, 0]);
    let dma = CodecDma {
        lpaif: 1,
        index: 1,
        mask: 3,
    };
    assert_eq!(set(Parameter::CodecDma(dma)), [1, 1, 3, 0]);
    let a = AudioIf {
        kind: 1,
        index: 2,
        mode: 3,
        shared_out: false,
        slots: 3,
        slot_count: 2,
        slot_width: 32,
        lanes: 1,
        rate: 48000,
        sync_source: 1,
        sync_mode: 2,
        invert_sync: true,
        delay: 1,
        clock: 4,
        invert_internal: false,
        invert_external: true,
    };
    // struct param_id_audio_if_intf_cfg has 36 bytes.
    assert_eq!(
        set(Parameter::AudioIf(a)),
        [
            0x0002_0001,
            3,
            3,
            0x0020_0002,
            1,
            48000,
            0x0002_0001,
            0x0001_0001,
            0x0100_0004,
            0
        ]
    );
    assert_eq!(
        set(Parameter::FrameDuration(1000, Some((1, 100_000)))),
        [1000, 1, 1, 100_000]
    );
    assert_eq!(set(Parameter::DisplayPort(3, 0, 1)), [3, 0, 1, 0]);
}
#[test]
fn processing_parameters() {
    assert_eq!(set(Parameter::Enable(true)), [1]);
    assert_eq!(set(Parameter::Volume(0x2000)), [0x2000]);
    assert_eq!(set(Parameter::Gain(0x2000)), [0x2000, 0]);
    assert_eq!(set(Parameter::Logging(1, 2, 3)), [1, 2, 3]);
    assert_eq!(set(Parameter::Feedback(0, &[0, 0])), [2, 0, 0, 0, 0, 0]);
    assert_eq!(
        set(Parameter::FeedbackMap(&[1, 2, 3, 4])),
        [4, 1, 2, 3, 4, 0]
    );
    let h = Handle::new(9).unwrap();
    let ring = Circular {
        ring: 0x1_0000_1000,
        bytes: 8192,
        map: h,
        position: 0x2000,
        position_map: h,
    };
    assert_eq!(
        set(Parameter::Circular(ring)),
        [0x1000, 1, 8192, 9, 0x2000, 0, 9]
    );
    assert_eq!(
        set(Parameter::Raw(0x0800_2222, &[1, 2, 3, 4, 5])),
        [0x0403_0201, 5]
    );
    let cases = [
        Parameter::Raw(0, &[1]),
        Parameter::FeedbackMap(&[1]),
        Parameter::Feedback(0, &[]),
        Parameter::CodecDma(CodecDma {
            lpaif: 1,
            index: 0,
            mask: 1,
        }),
        Parameter::FrameDuration(10, Some((11, 20))),
    ];
    for p in cases {
        let c = Configure {
            destination: 1,
            settings: &[Setting::new(1, p)],
        };
        assert_eq!(encode(&c), Err(Error::Range), "{p:?}");
    }
    let c = Configure {
        destination: 1,
        settings: &[Setting::new(0, Parameter::Enable(true))],
    };
    assert_eq!(encode(&c), Err(Error::Identifier));
}
#[test]
fn grouped_settings_start_on_eight_bytes() {
    let settings = [
        Setting::new(5, Parameter::Enable(true)),
        Setting::new(6, Parameter::Protection(0)),
    ];
    let c = Configure {
        destination: 1,
        settings: &settings,
    };
    let w = words(&encode(&c).unwrap().1);
    assert_eq!(w[3], 44);
    assert_eq!(w[4..9], [5, key::MODULE_ENABLE, 4, 0, 1]);
    assert_eq!(w[10..], [6, key::SP_OP_MODE, 4, 0, 0]);
}
#[test]
fn compressed_formats() {
    let reformat = |format| {
        encode(&Reformat {
            instance: 0x6001,
            format,
        })
    };
    let (e, b) = reformat(Format::Mp3).unwrap();
    assert_eq!(e.opcode, 0x0400_1001);
    assert_eq!(words(&b), [6, 0x0900_1009, 0]);
    let (_, b) = reformat(Format::Aac(44100, 2)).unwrap();
    assert_eq!(words(&b), [6, 0x0900_1001, 12, 0x0005_0000, 2, 44100]);
    let flac = Flac {
        rate: 96000,
        channels: 2,
        bits: 24,
        block: (16, 4096),
        frame: (11, 9000),
    };
    let (_, b) = reformat(Format::Flac(flac)).unwrap();
    assert_eq!(b.len(), 12 + 20);
    let opus = Opus {
        version: 1,
        channels: 2,
        skip: 312,
        rate: 48000,
        gain: 0,
        family: 0,
        streams: 1,
        coupled: 1,
        map: [0, 1, 0, 0, 0, 0, 0, 0],
    };
    let (_, b) = reformat(Format::Opus(opus)).unwrap();
    assert_eq!(b.len(), 12 + 28);
    assert_eq!(b[12..24], [1, 0, 1, 0, 1, 2, 0x38, 1, 0x80, 0xbb, 0, 0]);
    assert_eq!(b[24..], [0, 0, 0, 1, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(reformat(Format::Pcm(STEREO)), Err(Error::Format));
    assert_eq!(reformat(Format::Aac(0, 2)), Err(Error::Format));
    let bad = Flac {
        block: (4096, 16),
        ..flac
    };
    assert_eq!(reformat(Format::Flac(bad)), Err(Error::Format));
    let bad = Opus { coupled: 2, ..opus };
    assert_eq!(reformat(Format::Opus(bad)), Err(Error::Format));
    assert_eq!(Format::Opus(opus).decoder(), Some(id::OPUS_DEC));
    assert_eq!(Format::Pcm(STEREO).decoder(), None);
}
#[test]
fn data_buffers() {
    let map = Handle::new(3).unwrap();
    let buffer = Buffer {
        address: 0x1_0000_2000,
        map,
        bytes: 1920,
    };
    let write = Write {
        instance: 0x6001,
        buffer,
        timestamp: 5 << 32 | 6,
        flags: Flags::TIMESTAMP | Flags::LAST,
    };
    let (e, b) = encode(&write).unwrap();
    assert_eq!((e.opcode, e.reply), (0x0400_100a, Reply::Data));
    assert_eq!(
        words(&b),
        [0x2000, 1, 3, 1920, 6, 5, 0xc000_0000, 0, 0, 0, 0]
    );
    let read = Read {
        instance: 0x6002,
        buffer,
    };
    assert_eq!(
        words(&encode(&read).unwrap().1),
        [0x2000, 1, 3, 1920, 0, 0, 0, 0]
    );
    assert_eq!(words(&encode(&End(0x6001)).unwrap().1), [0, 0, 0, 4, 1]);
    assert_eq!(encode(&End(0)), Err(Error::Identifier));
    let empty = Read {
        buffer: Buffer { bytes: 0, ..buffer },
        ..read
    };
    assert_eq!(encode(&empty), Err(Error::Range));

    let done: Vec<u8> = [0x2000u32, 1, 3, 0, 0, 0, 0, 0]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    let op = data::DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2;
    assert_eq!(
        Notice::parse(op, &done),
        Ok(Some(Notice::Written {
            address: 0x1_0000_2000,
            map: 3,
            status: 0
        }))
    );
    assert_eq!(Notice::parse(op, &done[..28]), Err(Error::Short));
    let done: Vec<u8> = [0u32, 0x2000, 1, 3, 960, 64, 7, 0, 1 << 31, 1, 0, 0, 0, 0, 0]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    let op = data::DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2;
    let Ok(Some(Notice::Read { address, data, .. })) = Notice::parse(op, &done) else {
        panic!()
    };
    assert_eq!((address, data.bytes, data.offset), (0x1_0000_2000, 960, 64));
    assert!(data.flags.contains(Flags::TIMESTAMP) && data.timestamp == 7);
    assert_eq!(
        Notice::parse(0x0500_1001, &[1, 0, 0, 0, 0, 0, 0, 0]),
        Ok(Some(Notice::Rendered {
            instance: 1,
            status: 0
        }))
    );
    assert_eq!(Notice::parse(0x0500_1009, &[]), Ok(None));
    assert_eq!(Position::new(1, [2, 3, 4], 2), None);
    let p = Position::new(2, [2, 3, 4], 2).unwrap();
    assert_eq!((p.index, p.timestamp), (2, 4 << 32 | 3));
}
#[test]
fn resource_votes() {
    let clock = Clock::i2s(prm::clock::PRI_MI2S_IBIT, 48000, 24).unwrap();
    assert_eq!(clock.rate, 3_072_000);
    assert_eq!(Clock::i2s(1, 48000, 16).unwrap().rate, 1_536_000);
    assert_eq!(Clock::i2s(1, u32::MAX, 16), Err(Error::Range));
    let vote = Vote {
        resource: Resource::Clock(clock),
        enable: true,
    };
    // prm_cmd_request_rsc_t.
    let (e, b) = encode(&vote).unwrap();
    assert_eq!((e.destination, e.opcode), (2, 0x0100_100f));
    assert_eq!(e.reply, Reply::Specific(0x0200_1002));
    assert_eq!(
        words(&b),
        [
            0,
            0,
            0,
            36,
            2,
            0x0800_102c,
            20,
            0,
            1,
            0x100,
            3_072_000,
            1,
            0
        ]
    );
    let (e, b) = encode(&Vote {
        enable: false,
        ..vote
    })
    .unwrap();
    assert_eq!(
        (e.opcode, e.reply),
        (0x0100_1010, Reply::Specific(0x0200_1003))
    );
    assert_eq!(words(&b), [0, 0, 0, 24, 2, 0x0800_102c, 8, 0, 1, 0x100]);
    for (resource, key, value) in [
        (Resource::Core(Core::Codec), 0x0800_1032, 2),
        (Resource::Awake, 0x0800_1a6e, 1),
    ] {
        let (_, b) = encode(&Vote {
            resource,
            enable: true,
        })
        .unwrap();
        assert_eq!(words(&b), [0, 0, 0, 20, 2, key, 4, 0, value]);
    }
    let ear = Resource::EarPa(EarPa {
        mute: 0x06ac_0418,
        fifo: 0x06ad_4020,
        commands: (5, 6),
    });
    let (_, b) = encode(&Vote {
        resource: ear,
        enable: true,
    })
    .unwrap();
    // audio_hw_codec_reg_info_t: a count and two entries of 32 bytes.
    assert_eq!(b.len(), 16 + 16 + 4 + 64);
    let zero = Vote {
        resource: Resource::Clock(Clock::new(1, 0)),
        enable: true,
    };
    assert_eq!(encode(&zero), Err(Error::Range));
    assert_eq!(
        Outcome::parse(&[1, 0, 0, 0, 2, 0, 0, 0]),
        Ok(Outcome { key: 1, status: 2 })
    );
    assert_eq!(Outcome::parse(&[0; 7]), Err(Error::Short));
}
proptest! {
    #[test]
    fn raw_parameters_keep_their_bytes(id in 1u32.., bytes in prop::collection::vec(any::<u8>(), 1..200)) {
        let settings = [Setting::new(1, Parameter::Raw(id, &bytes))];
        let c = Configure { destination: 1, settings: &settings };
        let (e, b) = encode(&c).unwrap();
        prop_assert!(e.len % 4 == 0 && e.len - 32 - bytes.len() < 4);
        prop_assert_eq!(&b[32..32 + bytes.len()], &bytes[..]);
        prop_assert!(b[32 + bytes.len()..].iter().all(|&b| b == 0));
    }
    #[test]
    fn responses_never_panic(op: u32, b in prop::collection::vec(any::<u8>(), 0..80)) {
        let _ = Event::parse(&b);
        let _ = Outcome::parse(&b);
        for op in [op, 0x0500_1001, 0x0500_1004, 0x0500_1005] {
            let _ = Notice::parse(op, &b);
        }
        for op in [0x0100_100c, 0x0100_1026] {
            let _ = apm::translation(op, &b);
        }
    }
}
#[test]
fn parameters_stay_in_shared_memory() {
    use audioreach::remote::{Order, Parameters, Place, Remote, libraries};
    let place = Place {
        address: 0x1001_2000_3008,
        map: Handle::new(7).unwrap(),
        bytes: 40,
    };
    let order = Order::Open;
    let (e, b) = encode(&Remote { order, place }).unwrap();
    assert_eq!(
        (e.destination, e.opcode, e.reply),
        (1, 0x0100_1000, Reply::Basic)
    );
    assert_eq!(words(&b), [0x2000_3008, 0x1001, 7, 40]);
    let order = Order::Libraries;
    let (e, _) = encode(&Remote { order, place }).unwrap();
    assert_eq!((e.destination, e.opcode), (3, 0x0100_101e));
    let place = Place {
        address: 4,
        ..place
    };
    assert_eq!(encode(&Remote { order, place }), Err(Error::Range));

    let mut out = [0xaa; 48];
    let mut all = Parameters::new(&mut out);
    // The size is exact, and the next one starts on 8 bytes.
    all.raw(0x4007, 0x0800_1030, &[1, 2]).unwrap();
    all.set(&Setting::new(0x4007, Parameter::Enable(true)))
        .unwrap();
    assert_eq!(all.len(), 48);
    assert_eq!(all.raw(1, 2, &[]), Err(Error::Space));
    assert_eq!(all.raw(0, 2, &[]), Err(Error::Identifier));
    let enable = Parameter::Enable(true).key();
    let expected = [
        0x4007,
        0x0800_1030,
        2,
        0,
        0x201,
        0,
        0x4007,
        enable,
        4,
        0,
        1,
        0,
    ];
    assert_eq!(words(&out), expected);

    let mut out = [0xaa; 24];
    let rows = [&[1u8, 2, 3][..], &[4, 5, 6, 7]];
    assert_eq!(libraries(&mut out, 2, 1, rows.into_iter()), Ok(20));
    assert_eq!(words(&out), [2, 2, 1, 0x0003_0201, 0x0706_0504, 0]);
}
