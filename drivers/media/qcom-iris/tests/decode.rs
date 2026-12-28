//! Decoding from the first header to the end of the stream.
mod common;
use common::{
    Core, bring_up, cfg, clean, decoder, feed, header, instance, next, offer, open, read, release,
    run, world,
};
use hw::{Mmio, time::ms};
use qcom_iris::{
    Codec, Decoder, End, Error, Event, Id, Invalid, Operation as Op, Phase, Pixel, Port,
    SCRATCH_WORDS, Sequence, Setup, Unsupported,
};
use qcom_iris_model::{Item, Model, Port as Provider, Power};
use sim::Sim;
use vidc_hfi::gen2::id::{command, property as p};

/// Start a core with one open session and hand both to the test.
fn with(
    decoder: Decoder,
    test: impl AsyncFnOnce(&Sim<Model>, &mut Core<'_, sim::SimMmio<Model>>, Id),
) {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    s.run_within(ms(500), async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = c
            .register(&mut Some(instance(&s, Setup::Decode(decoder))))
            .unwrap();
        run(&s, &mut c, id, Op::Open).await.unwrap();
        test(&s, &mut c, id).await;
        clean(&s);
        c.stop(
            &s,
            &mut Provider {
                sim: &s,
                power: &mut power,
            },
        )
        .await
        .unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    })
    .expect("bounded");
}
fn script(s: &Sim<Model>, id: Id, item: Item) {
    s.with_device(|m, _| m.script(id.raw(), item));
}
/// Feed the header and start the output at its format.
async fn begin<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>, id: Id, first: Item) {
    script(s, id, first);
    run(s, c, id, Op::Start(Port::Input)).await.unwrap();
    feed(s, c, id, 0, b"header", 7).unwrap();
    let Event::Settings(Ok(_)) = next(s, c, id).await.unwrap() else {
        panic!("no header");
    };
    run(s, c, id, Op::Start(Port::Output)).await.unwrap();
}

#[test]
fn every_codec_decodes_a_picture() {
    for codec in [Codec::H264, Codec::Hevc, Codec::Vp9, Codec::Av1] {
        with(decoder(codec), async |s, c, id| {
            script(s, id, Item::picture(b"pixels").header(header(300, 230)));
            run(s, c, id, Op::Start(Port::Input)).await.unwrap();
            let input = feed(s, c, id, 0, b"stream", 7).unwrap();
            let Event::Settings(Ok(format)) = next(s, c, id).await.unwrap() else {
                panic!("no header");
            };
            assert_eq!((format.size.width, format.size.height), (304, 240));
            assert_eq!(
                (format.crop.size.width, format.crop.size.height),
                (300, 230)
            );
            assert_eq!((format.pixel, format.pictures), (Pixel::Nv12Ubwc, 4));
            run(s, c, id, Op::Start(Port::Output)).await.unwrap();
            let output = offer(s, c, id, 0).unwrap();
            let Event::Input(done) = next(s, c, id).await.unwrap() else {
                panic!("no input");
            };
            assert_eq!(done.ticket, input);
            release(c, id, Port::Input, input);
            let Event::Output(done) = next(s, c, id).await.unwrap() else {
                panic!("no output");
            };
            assert_eq!(
                (done.ticket, done.retained, done.end),
                (output, false, None)
            );
            assert_eq!(
                (done.payload.len, done.tag.id, done.tag.time_us),
                (6, 0x100, 7)
            );
            assert!(done.report.picture.sync() && done.report.ratio == 2 << 16);
            assert_eq!(read(s, c, id, output, 6), b"pixels");
            release(c, id, Port::Output, output);
            s.with_device(|m, _| {
                let sample = m.samples().next().unwrap();
                assert_eq!((&sample.data[..], sample.bytes), (&b"stream"[..], 6));
            });
            for op in [Op::Stop(Port::Output), Op::Stop(Port::Input), Op::Close] {
                run(s, c, id, op).await.unwrap();
            }
            assert_eq!(c.instance(id).unwrap().phase(), Phase::Closed);
            c.unregister(id).unwrap();
        });
    }
}

#[test]
fn new_settings_continue_with_new_or_old_buffers() {
    for reallocate in [true, false] {
        with(decoder(Codec::Hevc), async |s, c, id| {
            begin(s, c, id, Item::picture(b"one").header(header(320, 240))).await;
            offer(s, c, id, 0).unwrap();
            offer(s, c, id, 1).unwrap();
            assert!(matches!(next(s, c, id).await.unwrap(), Event::Input(_)));
            assert!(matches!(next(s, c, id).await.unwrap(), Event::Output(_)));
            // The same input is read again after the change.
            script(s, id, Item::picture(b"two").header(header(160, 128)));
            feed(s, c, id, 1, b"smaller", 9).unwrap();
            let Event::Settings(Ok(format)) = next(s, c, id).await.unwrap() else {
                panic!("no change");
            };
            assert_eq!(format.size.width, 160);
            // The output cannot start again before the last old picture.
            let Event::Output(last) = next(s, c, id).await.unwrap() else {
                panic!("no last picture");
            };
            assert_eq!((last.end, last.payload.len), (Some(End::Settings), 0));
            release(c, id, Port::Output, last.ticket);
            if reallocate {
                run(s, c, id, Op::Stop(Port::Output)).await.unwrap();
                run(s, c, id, Op::Start(Port::Output)).await.unwrap();
            } else {
                run(s, c, id, Op::Resume).await.unwrap();
            }
            offer(s, c, id, 1).unwrap();
            assert!(matches!(next(s, c, id).await.unwrap(), Event::Input(_)));
            let Event::Output(done) = next(s, c, id).await.unwrap() else {
                panic!("no picture");
            };
            assert_eq!(read(s, c, id, done.ticket, 3), b"two");
            assert_eq!(done.tag.time_us, 9);
        });
    }
}

#[test]
fn a_change_without_free_output_ends_by_notice() {
    with(decoder(Codec::Vp9), async |s, c, id| {
        begin(s, c, id, Item::default().header(header(320, 240))).await;
        let Event::Input(done) = next(s, c, id).await.unwrap() else {
            panic!("no input");
        };
        assert!(done.report.silent);
        script(s, id, Item::picture(b"x").header(header(160, 128)));
        feed(s, c, id, 1, b"change", 1).unwrap();
        assert!(matches!(
            next(s, c, id).await.unwrap(),
            Event::Settings(Ok(_))
        ));
        assert_eq!(next(s, c, id).await.unwrap(), Event::End(End::Settings));
        run(s, c, id, Op::Resume).await.unwrap();
    });
}

#[test]
fn a_drain_returns_everything_and_can_continue() {
    with(decoder(Codec::H264), async |s, c, id| {
        begin(s, c, id, Item::picture(b"a").header(header(320, 240))).await;
        for slot in 0..3 {
            offer(s, c, id, slot).unwrap();
        }
        feed(s, c, id, 1, b"more", 8).unwrap();
        let mut events = Vec::new();
        c.execute(s, id, Op::Drain, |_, e| events.push(e))
            .await
            .unwrap();
        assert_eq!(
            c.issue(s, id, Op::Drain).unwrap_err(),
            Error::Invalid(Invalid::State)
        );
        loop {
            let event = next(s, c, id).await.unwrap();
            events.push(event);
            if let Event::Output(done) = event
                && done.end == Some(End::Drain)
            {
                break;
            }
        }
        let count = |f: fn(&Event) -> bool| events.iter().filter(|e| f(e)).count();
        assert_eq!(count(|e| matches!(e, Event::Input(_))), 2);
        assert_eq!(count(|e| matches!(e, Event::Output(_))), 3);
        run(s, c, id, Op::Resume).await.unwrap();
        // Old tickets are still ready, so use fresh slots.
        feed(s, c, id, 2, b"again", 10).unwrap();
        offer(s, c, id, 3).unwrap();
        assert!(matches!(next(s, c, id).await.unwrap(), Event::Input(_)));
        assert!(matches!(next(s, c, id).await.unwrap(), Event::Output(_)));
    });
}

#[test]
fn references_come_back_by_reuse_or_release() {
    with(decoder(Codec::Hevc), async |s, c, id| {
        let first = Item::picture(b"key").referenced().header(header(320, 240));
        begin(s, c, id, first).await;
        let key = offer(s, c, id, 0).unwrap();
        next(s, c, id).await.unwrap();
        let Event::Output(done) = next(s, c, id).await.unwrap() else {
            panic!("no picture");
        };
        assert!(done.retained && done.ticket == key);
        // Not yet released by the client.
        assert!(c.recycle(s, id, key).is_err());
        release(c, id, Port::Output, key);
        // Queued again while two pictures still refer to it.
        let again = c.recycle(s, id, key).unwrap();
        assert_ne!(again, key);
        assert!(c.retire(s, id, key).is_err());
        for slot in 1..3 {
            script(s, id, Item::picture(b"p").referenced());
            let output = offer(s, c, id, slot).unwrap();
            feed(s, c, id, slot, b"frame", slot.into()).unwrap();
            next(s, c, id).await.unwrap();
            let Event::Output(done) = next(s, c, id).await.unwrap() else {
                panic!("no picture");
            };
            // The reused buffer stays untouched as long as it is needed.
            assert_eq!(done.ticket, output);
            release(c, id, Port::Output, output);
            if slot == 1 {
                c.retire(s, id, output).unwrap();
                assert!(c.retire(s, id, output).is_err());
                assert!(c.recycle(s, id, output).is_err());
                assert_eq!(next(s, c, id).await.unwrap(), Event::Retired(output));
            } else {
                s.with_device(|m, cx| {
                    let address = m
                        .seen()
                        .filter(|v| v.code == command::BUFFER && v.words[0] == 2)
                        .last()
                        .map(|v| u64::from(v.words[2]))
                        .unwrap();
                    assert!(m.forget(cx, id.raw(), address));
                });
                assert_eq!(next(s, c, id).await.unwrap(), Event::Retired(output));
            }
        }
        // The first picture is out of use by now.
        run(s, c, id, Op::Stop(Port::Output)).await.unwrap();
    });
}

#[test]
fn linear_output_decodes_into_work_memory() {
    let linear = Decoder {
        linear: true,
        ..decoder(Codec::Hevc)
    };
    with(linear, async |s, c, id| {
        let mut deep = header(320, 240);
        (deep.luma, deep.chroma) = (10, 10);
        begin(s, c, id, Item::picture(b"p010").header(deep)).await;
        assert_eq!(c.instance(id).unwrap().format().unwrap().pixel, Pixel::P010);
        s.with_device(|m, _| {
            assert_eq!(m.last(id.raw(), p::OPB_ENABLE), Some(&[1][..]));
            let stride = m.last(id.raw(), p::LINEAR_STRIDE_SCANLINE).unwrap();
            assert_eq!(stride, [384 << 16 | 256, 384 << 16 | 128]);
            // Four reference pictures of the sequence.
            let dpb = m
                .seen()
                .filter(|v| v.code == command::BUFFER && v.words[0] == 6);
            assert_eq!(dpb.count(), 4);
        });
    });
    // Rows need whole frames.
    with(
        Decoder {
            linear: true,
            ..decoder(Codec::H264)
        },
        async |s, c, id| {
            let fields = Sequence {
                coded_frames: 0,
                ..header(320, 240)
            };
            script(s, id, Item::picture(b"").header(fields));
            run(s, c, id, Op::Start(Port::Input)).await.unwrap();
            feed(s, c, id, 0, b"fields", 0).unwrap();
            let refusal = Error::Unsupported(Unsupported::Format);
            assert_eq!(next(s, c, id).await.unwrap(), Event::Settings(Err(refusal)));
            assert_eq!(c.issue(s, id, Op::Start(Port::Output)), Err(refusal));
        },
    );
}

#[test]
fn a_stream_beyond_the_limit_is_refused() {
    with(decoder(Codec::H264), async |s, c, id| {
        script(s, id, Item::picture(b"").header(header(640, 480)));
        run(s, c, id, Op::Start(Port::Input)).await.unwrap();
        feed(s, c, id, 0, b"large", 0).unwrap();
        let refusal = Error::Invalid(Invalid::Workspace);
        assert_eq!(next(s, c, id).await.unwrap(), Event::Settings(Err(refusal)));
        assert_eq!(c.issue(s, id, Op::Start(Port::Output)), Err(refusal));
        // The way out is a new session.
        run(s, c, id, Op::Stop(Port::Input)).await.unwrap();
        run(s, c, id, Op::Close).await.unwrap();
        let old = c.unregister(id).unwrap().into_storage();
        assert!(hw::DmaBuffer::len(&old.work) > 0);
    });
}

/// The vendor order of the messages up to the first start.
#[test]
fn input_start_sends_the_vendor_settings() {
    with(decoder(Codec::H264), async |s, c, id| {
        run(s, c, id, Op::Start(Port::Input)).await.unwrap();
        s.with_device(|m, _| {
            let codes: Vec<_> = m
                .seen()
                .filter(|v| v.session == id.raw())
                .map(|v| (v.code, v.port))
                .collect();
            let at = |code| codes.iter().position(|v| v.0 == code).unwrap();
            assert_eq!(codes[0], (p::CODEC, 0));
            assert_eq!(codes[1], (p::SECURE, 0));
            assert!(at(p::STAGE) < at(p::COMV_BUFFER_COUNT));
            assert!(at(p::COMV_BUFFER_COUNT) < at(command::SUBSCRIBE_MODE));
            assert!(at(command::SUBSCRIBE_MODE) < at(p::BITSTREAM_RESOLUTION));
            assert!(at(p::BITSTREAM_RESOLUTION) < at(command::DELIVERY_MODE));
            assert_eq!(codes.last(), Some(&(command::START, 1)));
            assert_eq!(
                m.last(id.raw(), p::BITSTREAM_RESOLUTION),
                Some(&[0x0140_00f0][..])
            );
            assert_eq!(
                m.last(id.raw(), p::CONCEAL_COLOR_8BIT),
                Some(&[0x0802_0010][..])
            );
        });
    });
}

#[test]
fn a_seek_returns_all_buffers_and_keeps_the_format() {
    with(decoder(Codec::H264), async |s, c, id| {
        begin(s, c, id, Item::picture(b"a").header(header(320, 240))).await;
        for slot in 1..4 {
            feed(s, c, id, slot, b"queued", slot.into()).unwrap();
        }
        let mut events = 0;
        c.execute(s, id, Op::Stop(Port::Input), |_, e| {
            assert!(matches!(e, Event::Input(_)));
            events += 1;
        })
        .await
        .unwrap();
        assert_eq!(events, 4);
        run(s, c, id, Op::Stop(Port::Output)).await.unwrap();
        run(s, c, id, Op::Start(Port::Input)).await.unwrap();
        run(s, c, id, Op::Start(Port::Output)).await.unwrap();
        assert!(c.instance(id).unwrap().streaming(Port::Output));
    });
}
