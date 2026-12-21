//! Dynamic AVCS descriptors and compressed SlimBus profiles.
//! Sizes use the LC3-enabled revision of apr_audio-v2.h.
use q6::{
    Command, Direction,
    Direction::{Capture, Playback},
    Error, Id, Layout, Parameter, Reply, Service,
    afe::{
        self,
        offload::{self as bt, Decoder, Encoder, Program, lc3},
    },
    asm::codec::{self, Aac},
    avcs::modules::{self, Load, Module},
    pcm::Channels,
};

fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}
fn body(cmd: &impl Command, layout: Layout) -> (Id, Vec<u8>) {
    let mut bytes = [0xaa; 256];
    let encoded = cmd.encode(&mut bytes).unwrap();
    let at = match layout {
        Layout::Legacy => 16,
        Layout::Instances => 20,
    };
    assert_eq!(encoded.service, Service::Afe);
    let (p, tail) = Parameter::parse(layout, &bytes[at..encoded.len]).unwrap();
    assert_eq!(tail.len(), 0);
    assert!(bytes[encoded.len..].iter().all(|v| *v == 0xaa));
    let record = (p.id, p.data.to_vec());
    assert_eq!(cmd.encode(&mut bytes[..encoded.len - 1]), Err(Error::Short));
    record
}
fn pcm(rate: u32) -> afe::Media {
    afe::Media {
        rate,
        bits: 24,
        channels: 2,
        data: afe::Data::Pcm,
    }
}
fn link(dir: Direction, layout: Layout) -> afe::Config<'static> {
    afe::Config::linux(
        afe::slimbus::port(7, dir).unwrap(),
        layout,
        afe::Media {
            channels: 1,
            bits: 16,
            ..pcm(48000)
        },
        afe::Interface::Slimbus(1, &[141]),
    )
}
fn records(p: &Program<'_>) -> Vec<(Id, Vec<u8>)> {
    let t = p.transport();
    let b = body(&t, t.layout).1;
    assert_eq!(b.len(), 204);
    assert_eq!(b[8..13], [3, 0, 1, 0, 141]);
    let controls = p
        .controls()
        .map(|c| {
            let v = body(&c, t.layout);
            assert_eq!(v.0, c.id());
            v
        })
        .collect::<Vec<_>>();
    let media = &controls.iter().find(|v| v.0 == bt::MEDIA).unwrap().1;
    assert_eq!(
        (media.len(), word(media, 0), word(media, 8), word(media, 12)),
        (16, 1, 0x20018, 0)
    );
    controls
}
fn custom() -> bt::Custom {
    bt::Custom {
        rate: 48000,
        channels: Channels::standard(2, false).unwrap(),
        size: 4,
    }
}
const AAC: Aac = Aac {
    framing: 3,
    object: 5,
    channels: 2,
    rate: 48000,
};
const SBC: bt::Sbc = bt::Sbc {
    subbands: 8,
    blocks: 16,
    mode: 9,
    snr: true,
    bitrate: 328_000,
    rate: 0,
};
const FEEDBACK: bt::Feedback = bt::Feedback {
    instance: 0x8000_0037,
    enabled: true,
};
const ABR: bt::Abr<'static> = bt::Abr {
    levels: &[(1, 380_000), (7, 985_000)],
    feedback: FEEDBACK,
};
const SPEECH: bt::Speech = bt::Speech {
    mode: 0xc800_0003,
    swapping: 2,
};
const CONTROL: [bt::FrameControl; 2] = [
    bt::FrameControl { kind: 0, value: 75 },
    bt::FrameControl {
        kind: 2,
        value: 0xf000_0001,
    },
];

#[test]
fn avcs_echoes_classes_identifiers_and_full_handles() {
    let req = Load(Module::Packetizer(bt::COP), Some(Module::Encoder(bt::SBC)));
    let mut out = [0xee; 60];
    let e = req.encode(&mut out).unwrap();
    assert_eq!(
        (e.service, e.opcode, e.len, e.reply),
        (
            Service::Core,
            modules::LOAD,
            60,
            Reply::Service(modules::LOADED)
        )
    );
    assert_eq!(&out[..12], &[0; 12]);
    let words = out[12..]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| u32::from_le_bytes(*b))
        .collect::<Vec<_>>();
    assert_eq!(words, [44, 2, 4, 0x1322a, 0, 0, 0, 2, 0x10bf2, 0, 0, 0]);
    assert_eq!(req.response(&out[16..]), Err(Error::Handle));
    let handles = [0xaabb_ccdd_0000_0000_u64, 0x1122_3344_5566_7788];
    out[32..40].copy_from_slice(&handles[0].to_le_bytes());
    out[52..60].copy_from_slice(&handles[1].to_le_bytes());
    for at in [16, 20, 24, 28, 40, 44, 48] {
        let mut wrong = out;
        wrong[at] ^= 1;
        assert!(req.response(&wrong[16..]).is_err());
    }
    for end in 16..60 {
        assert!(req.response(&out[16..end]).is_err());
    }
    let loaded = req.response(&out[16..]).unwrap();
    assert_eq!(loaded.handles(), handles);
    let mut stop = [0; 60];
    let e = loaded.unload().encode(&mut stop).unwrap();
    assert_eq!((e.opcode, e.reply), (modules::UNLOAD, Reply::Basic));
    assert_eq!(out, stop);
    assert_eq!(Load(req.0, Some(req.0)).encode(&mut out), Err(Error::Field));
    assert_eq!(
        Load(Module::Decoder(0), None).encode(&mut out),
        Err(Error::Field)
    );
}

#[test]
fn encoder_union_framing_and_order() {
    let c = custom();
    let celt = bt::Celt {
        bitrate: 86_000,
        samples: 256,
        complexity: 10,
        prediction: 2,
        vbr: true,
    };
    let profiles = [
        (Encoder::Sbc(SBC), 200, 5),
        (Encoder::Celt(c, celt), 200, 5),
        (Encoder::Aac(AAC, 128_000, CONTROL), 192, 7),
        (Encoder::Aptx(c, 2, 1), 200, 7),
        (Encoder::Hd(c), 200, 5),
        (Encoder::Speech(c, SPEECH, FEEDBACK), 20, 7),
    ];
    for layout in [Layout::Legacy, Layout::Instances] {
        for (enc, extent, n) in profiles {
            let p = Program::encoder(link(Playback, layout), pcm(48000), &enc, false).unwrap();
            let r = records(&p);
            assert_eq!((r.len(), p.controls().len()), (n, n));
            assert_eq!(
                p.load(),
                Load(
                    Module::Packetizer(bt::COP),
                    Some(Module::Encoder(enc.format()))
                )
            );
            assert_eq!(r[0], (bt::ENCODE, enc.format().to_le_bytes().to_vec()));
            assert_eq!(r[1].0, bt::BLOCK);
            let b = &r[1].1;
            assert_eq!((word(b, 0), b.len()), (extent, extent as usize + 4));
            match enc {
                Encoder::Sbc(_) => {
                    assert_eq!(word(b, 12), 9);
                    assert_eq!(word(b, 16), 1);
                    assert_eq!(word(b, 20), 328_000);
                }
                Encoder::Celt(..) => assert_eq!(word(b, 24), 86000),
                Encoder::Aac(..) => {
                    assert_eq!(word(b, 4), 128_000);
                    assert_eq!(word(b, 12), 0x20003);
                    assert_eq!(r[2].0, Id::new(bt::ENCODER, 0x132ea));
                    assert_eq!(r[2].0, r[3].0);
                    assert_eq!(r[2].1, b[20..28]);
                    assert_eq!(r[3].1, b[28..36]);
                }
                Encoder::Aptx(..) => {
                    assert_eq!(word(b, 24), 2);
                    assert_eq!(r[2].0.parameter, 0x13205);
                    assert_eq!(word(&r[5].1, 0), 1);
                    assert_eq!(p.channel_mode(0).unwrap().id(), r[5].0);
                }
                Encoder::Speech(..) => {
                    assert_eq!(word(&r[2].1, 0), SPEECH.mode);
                    assert_eq!(r[4].0.parameter, bt::COMMUNICATION);
                    assert_eq!(r[6].0, bt::MATCH);
                }
                Encoder::Hd(_) => assert!(b[24..].iter().all(|v| *v == 0)),
                _ => unreachable!(),
            }
        }
    }
}

fn adaptive() -> bt::Adaptive<'static> {
    bt::Adaptive {
        frequency: 1,
        mtu: 512,
        channels: 3,
        latency: [[1, 7], [1, 11], [0, 0]],
        mode: 2,
        input: 3,
        fade: 40,
        sink: [0xcb; 11],
        abr: ABR,
    }
}
#[test]
fn adaptive_and_ldac_feedback_skip_union_overlap() {
    let ad = adaptive();
    for enc in [
        Encoder::Adaptive(custom(), &ad),
        Encoder::Ldac(
            custom(),
            bt::Ldac {
                bitrate: 330_000,
                mode: 4,
                mtu: 700,
                abr: Some(ABR),
            },
        ),
    ] {
        let p =
            Program::encoder(link(Playback, Layout::Instances), pcm(48000), &enc, true).unwrap();
        let r = records(&p);
        let (table_at, init) = if enc.format() == bt::ADAPTIVE {
            assert_eq!(r[2].0.parameter, 0x13324);
            assert_eq!(r[2].1, r[1].1[24..83]);
            assert_eq!(r[2].1[48..], [0xcb; 11]);
            assert_eq!(p.channel_mode(1).unwrap().id().parameter, 0x13354);
            (83, 5)
        } else {
            assert_eq!(r[1].1.len(), 143);
            assert_eq!(word(&r[1].1, 24), 330_000);
            assert!(p.channel_mode(1).is_err());
            (32, 4)
        };
        assert_eq!(r[init].0.parameter, 0x132e1);
        assert_eq!(r[init].1, r[1].1[table_at..table_at + 44]);
        assert_eq!(word(&r[init].1, 16), 985_000);
        let comm = &r[init + 1].1;
        assert_eq!(comm, &r[1].1[table_at + 44..table_at + 60]);
        assert_eq!((word(comm, 0), word(comm, 12)), (1, FEEDBACK.instance));
    }
}

const AIR: lc3::Air = lc3::Air {
    version: 1,
    rate: 48000,
    octets: 120,
    duration: 1,
    depth: 24,
    blocks: 1,
    quality: 0xb9,
    vendor: [0x5a; 16],
    mode: 0x8000_0002,
};
const LOCATION: lc3::Location = lc3::Location {
    mask: 0x8040_0004,
    id: 1,
    direction: 0,
};
const STREAM: lc3::Stream = lc3::Stream {
    id: 1,
    direction: 2,
    mask: 0x8001_0002_0004_0008,
};
#[test]
fn lc3_packed_stream_and_location_masks() {
    let out = lc3::Encoder {
        air: AIR,
        locations: &[LOCATION],
        streams: &[STREAM],
    };
    let enc = Encoder::Lc3(&out, FEEDBACK);
    let p = Program::encoder(link(Playback, Layout::Instances), pcm(48000), &enc, false).unwrap();
    assert_eq!(p.load().0, Module::Packetizer(bt::COP_V2));
    let r = records(&p);
    assert_eq!(r[2].1.len(), 145);
    assert_eq!(word(&r[2].1, 41), AIR.mode);
    assert_eq!(word(&r[2].1, 45), 1);
    assert_eq!(word(&r[2].1, 49), LOCATION.mask);
    assert_eq!(r[2].1[53..55], [1, 0]);
    assert!(r[2].1[55..].iter().all(|v| *v == 0));
    assert_eq!(r[3].0.parameter, bt::STREAM_INFO);
    assert_eq!(r[3].1[12..20], STREAM.mask.to_le_bytes());
    assert_eq!(p.channel_mode(0).unwrap().id().parameter, 0x13384);
    let input = lc3::Decoder {
        air: AIR,
        output: 2,
        locations: &[LOCATION],
        receive: &[STREAM],
        transmit: &[],
    };
    let d = Decoder::Lc3(&input, FEEDBACK);
    let p = Program::decoder(link(Capture, Layout::Legacy), pcm(48000), &d, None).unwrap();
    let r = records(&p);
    assert_eq!(p.load(), Load(Module::Depacketizer(bt::UNPACK_V2), None));
    assert_eq!((r[5].1.len(), word(&r[5].1, 45)), (65, 2));
    assert_eq!(r[6].1[12..20], STREAM.mask.to_le_bytes());
    assert_eq!(r[7].1, [0; 36]);
    assert_eq!(r.len(), 8);
}

#[test]
fn decoder_rate_congestion_and_presentation() {
    let ttp = bt::Presentation {
        enabled: true,
        default_offset: u32::MAX,
        time: 2500,
        settle: true,
        offsets: &[(0x9876_1234, 0x8080_f0ff)],
    };
    for (d, rate, n) in [
        (Decoder::Sbc(200, 200), 44100, 2),
        (Decoder::Aac(AAC, 0, 0), 48000, 2),
        (Decoder::Adaptive(true), 44100, 1),
        (Decoder::Adaptive(false), 48000, 1),
        (Decoder::Speech(SPEECH, FEEDBACK), 32000, 2),
        (Decoder::AdaptiveFeedback(FEEDBACK), 32000, 1),
        (Decoder::LdacFeedback(FEEDBACK), 48000, 1),
    ] {
        let p = Program::decoder(link(Capture, Layout::Legacy), pcm(rate), &d, Some(ttp)).unwrap();
        let r = records(&p);
        assert_eq!(p.load().count(), n);
        assert_eq!(word(&r[2].1, 4), rate);
        match d {
            Decoder::Adaptive(low) => {
                assert_eq!(word(&r[1].1, 4), 0x00e2_00e2);
                assert_eq!(r[4].1.len(), 137);
                assert_eq!(word(&r[4].1, 0), u32::from(low));
            }
            Decoder::Sbc(..) => assert_eq!(word(&r[1].1, 4), 0x00c8_00c8),
            Decoder::Aac(..) => {
                assert_eq!(word(&r[3].1, 0), codec::AAC);
                assert_eq!(word(&r[4].1, 0), 0x50003);
                assert_eq!(r[4].1.len(), 137);
            }
            Decoder::Speech(..) => {
                assert_eq!(r[3].0, bt::MATCH);
                assert_eq!(word(&r[5].1, 4), 2);
            }
            _ => {
                assert_eq!(r[1].0.parameter, bt::COMMUNICATION);
                assert_eq!(word(&r[1].1, 0), 0);
                assert_eq!(word(&r[1].1, 12), FEEDBACK.instance);
                assert_eq!(r.len(), 5);
            }
        }
        let (id, b) = r.last().unwrap();
        assert_eq!(id.parameter, 0x132f0);
        assert_eq!(b.len(), 44);
        assert_eq!(
            (word(b, 0), word(b, 8), word(b, 16)),
            (u32::MAX, 0x10001, 0x8080_f0ff)
        );
    }
}

#[test]
fn reject_profiles_which_overrun_fields_or_conflict_with_timing() {
    let rx = link(Playback, Layout::Instances);
    let tx = link(Capture, Layout::Instances);
    let media = pcm(48000);
    let codec = Encoder::Sbc(SBC);
    assert!(Program::encoder(tx, media, &codec, false).is_err());
    assert!(Program::encoder(rx, pcm(44100), &codec, false).is_err());
    assert!(Program::decoder(tx, media, &Decoder::Sbc(128, 200), None).is_err());
    assert!(Program::decoder(tx, media, &Decoder::Adaptive(true), None).is_err());
    let over = lc3::Encoder {
        air: AIR,
        locations: &[LOCATION; 17],
        streams: &[STREAM],
    };
    let mut duplicate = adaptive();
    duplicate.abr.levels = &[(7, 1), (7, 2)];
    for enc in [
        Encoder::Sbc(bt::Sbc { subbands: 3, ..SBC }),
        Encoder::Aac(Aac { framing: 2, ..AAC }, 128_000, CONTROL),
        Encoder::Aac(
            Aac {
                object: 29,
                channels: 1,
                ..AAC
            },
            128_000,
            CONTROL,
        ),
        Encoder::Lc3(&over, FEEDBACK),
        Encoder::Adaptive(custom(), &duplicate),
    ] {
        let p = Program::encoder(rx, media, &enc, false).unwrap();
        assert!(p.controls().any(|cmd| cmd.encode(&mut [0; 256]).is_err()));
    }
}

#[test]
fn runtime_modes_and_ldac_limits() {
    let cfg = link(Playback, Layout::Instances);
    let media = pcm(48000);
    for mode in 0..=2 {
        let enc = Encoder::Aptx(custom(), mode, mode);
        let p = Program::encoder(cfg, media, &enc, false).unwrap();
        let live = body(&p.channel_mode(mode).unwrap(), cfg.layout);
        assert_eq!(word(&live.1, 0), mode);
        assert!(p.channel_mode(3).is_err());
        assert!(p.channel_mode(u32::MAX).is_err());
    }
    for (sync, mono) in [(3, 1), (2, 3), (u32::MAX, 0), (0, 0x10000)] {
        assert!(Program::encoder(cfg, media, &Encoder::Aptx(custom(), sync, mono), false).is_err());
    }
    let ldac = bt::Ldac {
        bitrate: 303_000,
        mode: 1,
        mtu: 679,
        abr: None,
    };
    for (settings, valid) in [
        (ldac, true),
        (
            bt::Ldac {
                bitrate: 990_000,
                ..ldac
            },
            true,
        ),
        (
            bt::Ldac {
                bitrate: 302_999,
                ..ldac
            },
            false,
        ),
        (
            bt::Ldac {
                bitrate: 990_001,
                ..ldac
            },
            false,
        ),
        (bt::Ldac { mode: 3, ..ldac }, false),
        (bt::Ldac { mtu: 678, ..ldac }, false),
    ] {
        let enc = Encoder::Ldac(custom(), settings);
        let p = Program::encoder(cfg, media, &enc, false).unwrap();
        assert_eq!(p.controls().all(|v| v.encode(&mut [0; 256]).is_ok()), valid);
    }
}
