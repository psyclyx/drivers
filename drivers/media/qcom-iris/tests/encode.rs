//! Encoding and its settings.
mod common;
use common::{
    Core, bring_up, cfg, clean, encoder, feed, instance, next, offer, open, read, run, size, world,
};
use hw::time::ms;
use qcom_iris::{
    Codec, Color, Control, Encoder, End, Error, Event, Header, Id, Invalid, Operation as Op, Pixel,
    Port, Quantizers, RateControl, SCRATCH_WORDS, Setup, Unsupported, sizes::References,
};
use qcom_iris_model::{Item, Model, Port as Provider, Power};
use sim::{Sim, SimMmio};
use vidc_hfi::gen2::id::{command, information, picture, property as p};

fn with(e: Encoder, test: impl AsyncFnOnce(&Sim<Model>, &mut Core<'_, SimMmio<Model>>, Id)) {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    s.run_within(ms(500), async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = c
            .register(&mut Some(instance(&s, Setup::Encode(e))))
            .unwrap();
        for op in [Op::Open, Op::Start(Port::Input), Op::Start(Port::Output)] {
            run(&s, &mut c, id, op).await.unwrap();
        }
        test(&s, &mut c, id).await;
        clean(&s);
        let mut provider = Provider {
            sim: &s,
            power: &mut power,
        };
        c.stop(&s, &mut provider).await.unwrap();
        clean(&s);
    })
    .expect("bounded");
}

#[test]
fn both_codecs_encode_and_drain() {
    for codec in [Codec::H264, Codec::Hevc] {
        with(encoder(codec), async |s, c, id| {
            for slot in 0..3u32 {
                let kind = if slot == 0 { picture::IDR } else { picture::P };
                s.with_device(|m, _| {
                    let item = Item {
                        kind,
                        ..Item::picture(&[slot as u8; 9])
                    };
                    m.script(id.raw(), item);
                });
                offer(s, c, id, slot).unwrap();
                feed(s, c, id, slot, b"raw", u64::from(slot) * 33_333).unwrap();
                assert!(matches!(next(s, c, id).await, Ok(Event::Input(_))));
                let Ok(Event::Output(done)) = next(s, c, id).await else {
                    panic!("no output");
                };
                assert_eq!(done.report.picture.sync(), slot == 0);
                assert_eq!(done.tag.time_us, u64::from(slot) * 33_333);
                assert_eq!(read(s, c, id, done.ticket, 9), [slot as u8; 9]);
            }
            offer(s, c, id, 3).unwrap();
            c.execute(s, id, Op::Drain, |_, _| {}).await.unwrap();
            let Ok(Event::Output(last)) = next(s, c, id).await else {
                panic!("no last buffer");
            };
            assert_eq!(last.end, Some(End::Drain));
            run(s, c, id, Op::Resume).await.unwrap();
            // Only the input resumes.
            s.with_device(|m, _| {
                let resumes: Vec<_> = m
                    .seen()
                    .filter(|v| v.code == command::RESUME)
                    .map(|v| v.port)
                    .collect();
                assert_eq!(resumes, [2]);
            });
            for op in [Op::Stop(Port::Input), Op::Stop(Port::Output), Op::Close] {
                run(s, c, id, op).await.unwrap();
            }
        });
    }
}

#[test]
fn settings_reach_the_firmware() {
    let e = Encoder {
        size: size(320, 180),
        pixel: Pixel::P010,
        control: RateControl::Constant,
        profile: 2,
        level: Some(5),
        high_tier: true,
        header: Header::Repeated,
        gop: 58,
        range: Some([
            Quantizers { i: 1, p: 2, b: 3 },
            Quantizers {
                i: 40,
                p: 41,
                b: 42,
            },
        ]),
        color: Color {
            description: Some([9, 16, 10]),
            full_range: false,
        },
        references: References {
            bidirectional: 3,
            bidirectional_layers: 3,
            ..References::default()
        },
        ..encoder(Codec::Hevc)
    };
    with(e, async |s, c, id| {
        let sync = Control::Sync;
        c.control(s, id, sync).unwrap();
        c.control(s, id, Control::Bitrate(3_000_000)).unwrap();
        assert!(c.control(s, id, Control::Quality(50)).is_err());
        hw::Sleep::sleep(s, ms(1)).await;
        s.with_device(|m, _| {
            let word = |code| m.last(id.raw(), code).unwrap()[0];
            assert_eq!(word(p::CODEC), 4);
            assert_eq!(word(p::RAW_RESOLUTION), 0x0140_00b4);
            // Rounded to blocks of 32, twelve rows are cut off again.
            assert_eq!(word(p::BITSTREAM_RESOLUTION), 0x0140_00c0);
            assert_eq!(m.last(id.raw(), p::FRAME_RATE), Some(&[30 << 16][..]));
            assert_eq!(word(p::COLOR_FORMAT), 3);
            assert_eq!(word(p::RATE_CONTROL), 1);
            assert_eq!(word(p::TOTAL_BITRATE), 3_000_000);
            assert_eq!((word(p::PROFILE), word(p::LEVEL), word(p::TIER)), (2, 5, 1));
            assert_eq!(word(p::SEQ_HEADER_MODE), 4);
            assert_eq!(word(p::REQUEST_SYNC_FRAME), 2);
            assert_eq!(word(p::MIN_QP_PACKED), 0x070f_0e0d);
            assert_eq!(word(p::MAX_QP_PACKED), 0x0736_3534);
            // Whole groups of four pictures.
            assert_eq!(word(p::MAX_GOP_FRAMES), 60);
            assert_eq!(word(p::MAX_B_FRAMES), 3);
            assert_eq!((word(p::LAYER_ENCODING_TYPE), word(p::LAYER_COUNT)), (3, 3));
            assert_eq!((word(p::STAGE), word(p::PIPE)), (2, 2));
            assert_eq!(word(p::SIGNAL_COLOR_INFO), 0x3509_100a);
            let crops: Vec<_> = m
                .seen()
                .filter(|v| v.code == p::CROP_OFFSETS)
                .map(|v| (v.port, v.words.clone()))
                .collect();
            assert_eq!(crops, [(2, vec![0, 0]), (1, vec![0, 12])]);
        });
    });
}

#[test]
fn a_damaged_bitstream_fails_the_session() {
    with(encoder(Codec::H264), async |s, c, id| {
        s.with_device(|m, _| {
            let item = Item {
                corrupt: true,
                ..Item::picture(b"x")
            };
            m.script(id.raw(), item);
        });
        offer(s, c, id, 0).unwrap();
        feed(s, c, id, 0, b"raw", 0).unwrap();
        assert!(matches!(next(s, c, id).await, Ok(Event::Input(_))));
        let error = qcom_iris::Fault::Session(information::DATA_CORRUPT).into();
        assert_eq!(next(s, c, id).await, Ok(Event::Failed(error)));
    });
}

#[test]
fn contradicting_settings_are_refused() {
    let plan = |e: Encoder| Setup::Encode(e).plan(2).map(|p| p.bytes() != 0);
    let base = encoder(Codec::Hevc);
    assert_eq!(plan(base), Ok(true));
    let wrong = Err(Error::Invalid(Invalid::Parameters));
    let quality = Encoder {
        control: RateControl::Quality,
        ..base
    };
    assert_eq!(plan(quality), Ok(true));
    let cases = [
        Encoder {
            quality: 0,
            ..quality
        },
        Encoder { bitrate: 0, ..base },
        Encoder {
            control: RateControl::Off,
            ..base
        },
        Encoder {
            quantizers: Some(Quantizers { i: 52, p: 0, b: 0 }),
            ..base
        },
        Encoder {
            references: References {
                bidirectional: 1,
                ..References::default()
            },
            ..base
        },
    ];
    for e in cases {
        assert_eq!(plan(e), wrong, "{e:?}");
    }
    assert_eq!(
        plan(Encoder {
            size: size(64, 64),
            ..base
        }),
        Err(Error::Invalid(Invalid::Geometry))
    );
    assert!(
        plan(Encoder {
            pixel: Pixel::P010,
            ..encoder(Codec::H264)
        })
        .is_err()
    );
    assert_eq!(
        Setup::Encode(encoder(Codec::Av1)).plan(2).err(),
        Some(Error::Unsupported(Unsupported::Codec))
    );
}
