//! ETB, FTB, metadata, reordering, DPB and dynamic changes.
use super::*;
use qcom_vidc::{Change, Encoder, Metadata, Quantizers, Settings};
use vidc_hfi::{extra, property};
use video::{Ownership, Span, Tag, Ticket};

fn held(driver: &Driver<'_>, id: Id, port: Port) -> u64 {
    driver.instance(id).unwrap().queue(port).occupied()
}
fn release(driver: &mut Driver<'_>, id: Id, port: Port, ticket: Ticket) {
    driver
        .session(id)
        .unwrap()
        .frames(port)
        .release(ticket)
        .unwrap();
}
fn record(value: extra::Content<'_>) -> Vec<u8> {
    let mut out = vec![0; 4096];
    let n = value.write(&mut out, 1, 2).unwrap();
    let last = extra::Content::End.write(&mut out[n..], 0, 0).unwrap();
    out.truncate(n + last);
    out
}
#[test]
fn primary_references_can_outlive_both_client_and_frame() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let mut setup = decoder(Pixel::Nv12Ubwc);
    setup.metadata = Metadata::TIMESTAMP;
    setup.extra_bytes[1] = 64;
    let id = start(&sim, &mut driver, setup);
    assert_eq!(sim.with_device(|m, _| m.registrations(id.raw())), 4);
    let request = stage(&sim, &mut driver, id, 0);
    let output = request.output.unwrap();
    let input = request.input.unwrap().ticket;
    let metadata = record(extra::Content::Timestamp(0x0807_0605_0403_0201));
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: b"image".to_vec(),
                extra: metadata.clone(),
                offset: 16,
                flags: Flags::READ_ONLY | Flags::SYNC,
                statistics: Some([26, 14]),
                picture: 1,
                ..Picture::default()
            },
        );
    });
    driver.enqueue(&sim, id, request).unwrap();
    assert_eq!(
        sim.run(driver.suspend(&sim, &mut power)),
        Err(Invalid::Busy.into())
    );
    assert!(
        driver
            .session(id)
            .unwrap()
            .frames(Port::Input)
            .cancel(input)
            .is_err()
    );
    let Event::Input(ticket, Status::NONE, src) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!((ticket, src.offset, src.filled), (input, 8, 6));
    sim.with_device(|m, _| {
        let sample = &m.samples()[0];
        assert_eq!(sample.data, b"source");
        assert_eq!(sample.time, 0x1_2233_4455);
        assert_eq!(sample.tag, ticket.generation() as u32);
    });
    release(&mut driver, id, Port::Input, input);
    let Event::Output(ticket, Status::NONE, frame) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(ticket, output);
    assert_eq!((frame.stream, frame.offset, frame.filled), (0, 16, 5));
    assert_eq!(frame.input, [src.tag, 0]);
    assert_eq!(frame.compression.unwrap().ratio, 26);
    assert_eq!(frame.picture, 1);
    assert_eq!(frame.size, [128, 128]);
    let mut view = driver.session(id).unwrap();
    let mut bytes = [0; 64];
    assert_eq!(view.read_extra(&sim, ticket, &mut bytes), Ok(64));
    assert_eq!(&bytes[..metadata.len()], metadata);
    let destination = view.frames(Port::Output);
    assert_eq!(
        destination.state().frame(ticket).unwrap().tag,
        Tag::new(0x80, 0x1_2233_4455)
    );
    destination.read(&sim, ticket, 0, &mut bytes[..5]).unwrap();
    assert_eq!(&bytes[..5], b"image");
    release(&mut driver, id, Port::Output, ticket);
    let q = driver.instance(id).unwrap().queue(Port::Output);
    assert_eq!(q.retained(), 1);
    assert_eq!(q.frame(ticket).unwrap().ownership, Ownership::Reference);
    assert!(
        driver
            .session(id)
            .unwrap()
            .read_extra(&sim, ticket, &mut bytes)
            .is_err()
    );
    sim.with_device(|m, cx| m.release(cx, id.raw(), frame.address, frame.tag));
    assert_eq!(next(&sim, &mut driver), Event::Reference(ticket));
    assert_eq!(held(&driver, id, Port::Output), 0);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn reordered_returns_preserve_output_tags_and_generations() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Tp10Ubwc));
    let first = stage(&sim, &mut driver, id, 0);
    let second = stage(&sim, &mut driver, id, 1);
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                hold: true,
                flags: Flags::READ_ONLY,
                ..Picture::default()
            },
        );
        m.picture(
            id.raw(),
            Picture {
                flags: Flags::CORRUPT,
                status: Status::SESSION_STREAM_CORRUPT,
                ..Picture::default()
            },
        );
    });
    driver.enqueue(&sim, id, first).unwrap();
    driver.enqueue(&sim, id, second).unwrap();
    for req in [first, second] {
        let Event::Input(ticket, ..) = next(&sim, &mut driver) else {
            panic!()
        };
        assert_eq!(ticket, req.input.unwrap().ticket);
        release(&mut driver, id, Port::Input, ticket);
    }
    let Event::Output(ticket, status, out) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(ticket, second.output.unwrap());
    assert_eq!(status, Status::SESSION_STREAM_CORRUPT);
    assert_eq!(out.time, 0x1_2233_4456);
    assert_eq!(out.flags, Flags::CORRUPT);
    release(&mut driver, id, Port::Output, ticket);
    assert_eq!(held(&driver, id, Port::Output), 1);
    assert!(sim.with_device(|m, cx| m.deliver(cx, id.raw())));
    let Event::Output(ticket, _, out) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(ticket, first.output.unwrap());
    sim.with_device(|m, cx| m.release(cx, id.raw(), out.address, 0));
    assert_eq!(next(&sim, &mut driver), Event::Reference(ticket));
    assert_eq!(held(&driver, id, Port::Output), 1);
    release(&mut driver, id, Port::Output, ticket);
    let third = stage(&sim, &mut driver, id, 0);
    assert!(third.output.unwrap().generation() > ticket.generation());
    assert!(driver.enqueue(&sim, id, first).is_err());
    driver.enqueue(&sim, id, third).unwrap();
    let mut side = Vec::new();
    sim.run(driver.execute(&sim, id, Op::Pause, |n| side.push(n.event)))
        .unwrap();
    assert!(matches!(&side[..], [Event::Input(..), Event::Output(..)]));
    release(&mut driver, id, Port::Input, third.input.unwrap().ticket);
    release(&mut driver, id, Port::Output, third.output.unwrap());
    issue(&sim, &mut driver, id, Op::Resume);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn secondary_surfaces_and_resume_after_reconfiguration() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let mut setup = decoder(Pixel::Nv12);
    setup.codec = Codec::Hevc;
    let id = start(&sim, &mut driver, setup);
    let original = *driver.instance(id).unwrap().memory().unwrap();
    assert_eq!(original.dpb.count, 4);
    driver.prime(&sim, id).unwrap();
    assert_eq!(driver.instance(id).unwrap().references(), 15);
    let req = stage(&sim, &mut driver, id, 0);
    driver.enqueue(&sim, id, req).unwrap();
    let Event::Input(ticket, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    release(&mut driver, id, Port::Input, ticket);
    assert_eq!(next(&sim, &mut driver), Event::Private(0));
    assert_eq!(driver.instance(id).unwrap().references(), 14);
    let Event::Output(ticket, _, returned) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(returned.stream, 1);
    driver.prime(&sim, id).unwrap();
    sim.advance(us(50));
    assert_eq!(driver.instance(id).unwrap().references(), 15);
    sim.with_device(|m, cx| m.sequence(cx, id.raw(), [192, 128], true, 6, false));
    assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
    assert_eq!(driver.prime(&sim, id), Err(Invalid::State.into()));
    assert_eq!(
        driver.issue(&sim, id, Op::Flush(Flush::Input)),
        Err(Invalid::State.into())
    );
    issue(&sim, &mut driver, id, Op::Flush(Flush::Output));
    assert_eq!(driver.instance(id).unwrap().references(), 0);
    assert_eq!(
        driver.session(id).unwrap().adapt(Pixel::P010, 4),
        Err(Invalid::Busy.into())
    );
    release(&mut driver, id, Port::Output, ticket);
    assert_eq!(
        driver.session(id).unwrap().adapt(Pixel::Nv12, 4),
        Err(Invalid::Parameters.into())
    );
    assert_eq!(
        driver.session(id).unwrap().adapt(Pixel::Tp10Ubwc, 4),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        driver.session(id).unwrap().adapt(Pixel::P010, 4),
        Err(Invalid::Capacity.into())
    );
    driver.session(id).unwrap().adapt(Pixel::P010, 6).unwrap();
    let mut ack = Vec::new();
    sim.run(driver.execute(&sim, id, Op::Refresh, |n| ack.push(n.event)))
        .unwrap();
    assert_eq!(ack.len(), 3);
    assert!(ack.iter().all(|e| matches!(e, Event::Released(_))));
    let next_plan = *driver.instance(id).unwrap().memory().unwrap();
    assert_eq!(next_plan.dpb.count, 6);
    assert_eq!(next_plan.internal[..2], original.internal[..2]);
    assert_eq!(sim.with_device(|m, _| m.registrations(id.raw())), 1);
    driver.continue_stream(&sim, id).unwrap();
    assert_eq!(driver.instance(id).unwrap().references(), 63);
    let new = stage(&sim, &mut driver, id, 0);
    driver.enqueue(&sim, id, new).unwrap();
    let Event::Input(ticket, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    release(&mut driver, id, Port::Input, ticket);
    assert_eq!(next(&sim, &mut driver), Event::Private(0));
    let Event::Output(ticket, _, returned) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(returned.size, [192, 128]);
    release(&mut driver, id, Port::Output, ticket);
    sim.with_device(|m, _| {
        assert_eq!(m.registrations(id.raw()), 4);
        assert!(m.commands().iter().any(|q| q.opcode == Opcode::Set
            && q.fields == [id.raw(), 1, property::PARAM_BUFFER_COUNT_ACTUAL, 2, 6, 6]));
    });
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn sufficient_change_is_checked_as_a_whole() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    for (size, depth) in [([112, 96], true), ([128, 128], false)] {
        let id = start(&sim, &mut driver, decoder(Pixel::Tp10Ubwc));
        sim.with_device(|m, cx| m.sequence(cx, id.raw(), size, depth, 3, true));
        assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
        assert_eq!(
            driver.instance(id).unwrap().setup().size,
            Size::new(128, 128).unwrap()
        );
        issue(&sim, &mut driver, id, Op::Abort);
        driver.unregister(id).unwrap();
    }
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn sufficient_sequence_restarts_held_picture_once_without_replacing_buffers() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    for pixel in [Pixel::Nv12Ubwc, Pixel::Nv12] {
        let id = start(&sim, &mut driver, decoder(pixel));
        if pixel == Pixel::Nv12 {
            driver.prime(&sim, id).unwrap();
            sim.advance(us(60));
        }
        let req = stage(&sim, &mut driver, id, 0);
        driver.enqueue(&sim, id, req).unwrap();
        sim.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 128], false, 3, true));
        sim.advance(us(60));
        let registrations = sim.with_device(|m, _| {
            assert!(m.awaiting_continue(id.raw()));
            m.clear_commands();
            m.registrations(id.raw())
        });
        assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Running);
        sim.advance(us(60));
        sim.with_device(|m, _| {
            assert!(!m.awaiting_continue(id.raw()));
            assert_eq!(m.registrations(id.raw()), registrations);
            assert_eq!(m.commands().len(), 1);
            assert_eq!(m.commands()[0].opcode, Opcode::Continue);
            assert_eq!(m.commands()[0].fields, [id.raw()]);
        });
        assert_eq!(driver.continue_stream(&sim, id), Err(Invalid::State.into()));
        let Event::Input(t, Status::NONE, _) = next(&sim, &mut driver) else {
            panic!()
        };
        assert_eq!(Some(t), req.input.map(|r| r.ticket));
        release(&mut driver, id, Port::Input, t);
        if pixel == Pixel::Nv12 {
            assert!(matches!(next(&sim, &mut driver), Event::Private(_)));
        }
        let Event::Output(t, Status::NONE, _) = next(&sim, &mut driver) else {
            panic!()
        };
        assert_eq!(Some(t), req.output);
        release(&mut driver, id, Port::Output, t);
        finish(&sim, &mut driver, id);
    }
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn sufficient_sequence_checks_interlace_and_hevc_bt2020_transitions() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    for (pixel, progressive, colour, changed) in [
        (Pixel::Nv12Ubwc, false, 1, true),
        (Pixel::Tp10Ubwc, true, 9, true),
        (Pixel::Tp10Ubwc, true, 1, false),
        (Pixel::Nv12Ubwc, true, 9, false),
    ] {
        let id = start(&sim, &mut driver, decoder(pixel));
        sim.with_device(|m, cx| m.signal(cx, id.raw(), progressive, colour));
        assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
        assert_eq!(
            driver.instance(id).unwrap().phase(),
            if changed {
                Phase::Changed
            } else {
                Phase::Running
            }
        );
        sim.advance(us(60));
        assert_eq!(
            sim.with_device(|m, _| m.awaiting_continue(id.raw())),
            changed
        );
        if changed {
            issue(&sim, &mut driver, id, Op::Flush(Flush::Output));
            driver.session(id).unwrap().adapt(pixel, 4).unwrap();
            issue(&sim, &mut driver, id, Op::Refresh);
            driver.continue_stream(&sim, id).unwrap();
            sim.advance(us(60));
            sim.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 128], pixel.ten_bit(), 3, true));
            assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
            assert_eq!(driver.instance(id).unwrap().phase(), Phase::Running);
            sim.advance(us(60));
            // A geometry-only event must not forget the last color and
            // picture structure when the stream returns to its initial mode.
            sim.with_device(|m, cx| m.signal(cx, id.raw(), true, 1));
            assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
            assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
        }
        finish(&sim, &mut driver, id);
    }
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn sufficient_sequence_crossing_pause_waits_for_resume() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut d, mut p) = active(&s, &mut buf);
    let id = start(&s, &mut d, decoder(Pixel::Nv12Ubwc));
    s.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 128], false, 3, true));
    issue(&s, &mut d, id, Op::Pause);
    s.advance(us(60));
    assert!(s.with_device(|m, _| m.awaiting_continue(id.raw())));
    assert_eq!(d.instance(id).unwrap().phase(), Phase::Paused);
    issue(&s, &mut d, id, Op::Resume);
    s.advance(us(60));
    assert!(!s.with_device(|m, _| m.awaiting_continue(id.raw())));
    assert_eq!(d.instance(id).unwrap().phase(), Phase::Running);
    finish(&s, &mut d, id);
    ended(&s, &mut d, &mut p);
}

#[test]
fn sufficient_sequence_crossing_stop_is_discarded_before_restart() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut d, mut p) = active(&s, &mut buf);
    let id = start(&s, &mut d, decoder(Pixel::Nv12Ubwc));
    s.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 128], false, 3, true));
    issue(&s, &mut d, id, Op::Stop);
    issue(&s, &mut d, id, Op::Start);
    s.advance(us(60));
    assert_eq!(d.instance(id).unwrap().phase(), Phase::Running);
    s.with_device(|m, _| {
        assert!(!m.awaiting_continue(id.raw()));
        assert!(!m.commands().iter().any(|op| op.opcode == Opcode::Continue));
    });
    finish(&s, &mut d, id);
    ended(&s, &mut d, &mut p);
}

#[test]
fn encoder_controls_metadata_and_explicit_empty_eos() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let mut setup = encoder();
    setup.settings = Settings::Encode(Encoder {
        long_term: 2,
        ..Encoder::new(2_000_000)
    });
    setup.metadata = Metadata::CROP | Metadata::FRAME_QP;
    setup.extra_bytes = [64, 64];
    let id = start(&sim, &mut driver, setup);
    for value in [
        Change::KeyFrame,
        Change::Bitrate(1_500_000),
        Change::Mark(1),
        Change::Use(3),
        Change::Quantizers(Quantizers {
            i: 12,
            p: 16,
            b: 18,
        }),
    ] {
        driver.change(&sim, id, value).unwrap();
    }
    for value in [
        Change::Bitrate(0),
        Change::Mark(2),
        Change::Use(4),
        Change::Quantizers(Quantizers {
            i: 52,
            p: 16,
            b: 18,
        }),
    ] {
        assert_eq!(
            driver.change(&sim, id, value),
            Err(Invalid::Parameters.into())
        );
    }
    let request = stage(&sim, &mut driver, id, 0);
    let ticket = request.input.unwrap().ticket;
    let out = request.output.unwrap();
    let source = record(extra::Content::InputCrop([0, 0, 128, 128]));
    let result = record(extra::Content::FrameQp([18, 661, 22, 15, 64]));
    assert_eq!(
        driver.enqueue(&sim, id, request),
        Err(Invalid::Metadata.into())
    );
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).pending(),
        0
    );
    assert_eq!(
        driver
            .session(id)
            .unwrap()
            .write_extra(&sim, ticket, &[0; 64]),
        Err(Invalid::Metadata.into())
    );
    driver
        .session(id)
        .unwrap()
        .write_extra(&sim, ticket, &source)
        .unwrap();
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: b"bitstream".to_vec(),
                extra: result.clone(),
                flags: Flags::END,
                ..Picture::default()
            },
        );
    });
    driver.enqueue(&sim, id, request).unwrap();
    assert_eq!(
        driver
            .session(id)
            .unwrap()
            .read_extra(&sim, out, &mut [0; 64]),
        Err(Invalid::Metadata.into())
    );
    let Event::Input(src_ticket, _, src) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(src_ticket, ticket);
    assert!(src.flags.contains(Flags::EXTRA));
    release(&mut driver, id, Port::Input, ticket);
    let Event::Output(dst_ticket, _, dst) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(dst_ticket, out);
    assert!(dst.flags.contains(Flags::EXTRA));
    assert_eq!(dst.filled, 9);
    let mut bytes = [0; 64];
    driver
        .session(id)
        .unwrap()
        .read_extra(&sim, dst_ticket, &mut bytes)
        .unwrap();
    assert_eq!(&bytes[..result.len()], result);
    release(&mut driver, id, Port::Output, dst_ticket);
    sim.with_device(|m, _| {
        assert_eq!(&m.samples()[0].data[..6], b"source");
        assert_eq!(&m.samples()[0].extra[..source.len()], source);
        assert!(m.commands().iter().any(|q| q.opcode == Opcode::Set
            && q.fields
                == [
                    id.raw(),
                    1,
                    property::CONFIG_VENC_TARGET_BITRATE,
                    1_500_000,
                    0xff
                ]));
    });
    let mut last = stage(&sim, &mut driver, id, 0);
    let mut input = last.input.unwrap();
    input.data = Span::prefix(0);
    last.input = Some(input);
    assert_eq!(
        driver.enqueue(&sim, id, last),
        Err(Invalid::Parameters.into())
    );
    input.flags = Flags::EOS;
    last.input = Some(input);
    driver
        .session(id)
        .unwrap()
        .write_extra(&sim, input.ticket, &source)
        .unwrap();
    driver.enqueue(&sim, id, last).unwrap();
    assert!(driver.instance(id).unwrap().draining());
    let Event::Input(ticket, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    release(&mut driver, id, Port::Input, ticket);
    let Event::Output(ticket, _, dst) = next(&sim, &mut driver) else {
        panic!()
    };
    assert!(dst.flags.contains(Flags::EOS));
    release(&mut driver, id, Port::Output, ticket);
    issue(&sim, &mut driver, id, Op::Flush(Flush::All));
    assert!(!driver.instance(id).unwrap().draining());
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn source_and_destination_can_be_queued_independently() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Nv12Ubwc));
    let req = stage(&sim, &mut driver, id, 0);
    let output = req.output.unwrap();
    driver
        .enqueue(&sim, id, Request { input: None, ..req })
        .unwrap();
    sim.advance(us(50));
    sim.run(driver.suspend(&sim, &mut power)).unwrap();
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).pending(),
        1
    );
    sim.run(driver.resume(&sim, &mut power)).unwrap();
    assert_eq!(next(&sim, &mut driver), Event::Prepared);
    issue(&sim, &mut driver, id, Op::Flush(Flush::Output));
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(output)
            .unwrap()
            .ownership,
        Ownership::Staged
    );
    driver
        .enqueue(
            &sim,
            id,
            Request {
                output: None,
                ..req
            },
        )
        .unwrap();
    let Event::Input(ticket, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    release(&mut driver, id, Port::Input, ticket);
    driver
        .enqueue(&sim, id, Request { input: None, ..req })
        .unwrap();
    let Event::Output(ticket, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(ticket, output);
    release(&mut driver, id, Port::Output, ticket);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn vp9_reconfiguration_reserves_old_private_pictures_until_late_returns() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let setup = Setup {
        codec: Codec::Vp9,
        output_count: 9,
        ..decoder(Pixel::Nv12)
    };
    let id = start(&sim, &mut driver, setup);
    retain_vp9(&sim, &mut driver, id);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
pub(super) fn retain_vp9<F: video::Memory>(
    sim: &World,
    driver: &mut Core<'_, SimMmio<Model>, F>,
    id: Id,
) {
    let first = *driver.instance(id).unwrap().memory().unwrap();
    let previous = first.dpb;
    driver.prime(sim, id).unwrap();
    sim.advance(us(60));
    sim.with_device(|m, cx| {
        m.retain(id.raw(), 2);
        m.sequence(cx, id.raw(), [112, 112], false, 9, false);
    });
    // The sequence change and pause can cross in the two HFI queues.
    issue(sim, driver, id, Op::Pause);
    issue(sim, driver, id, Op::Resume);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
    let mut returns = Vec::new();
    sim.run(driver.execute(sim, id, Op::Flush(Flush::Output), |n| {
        returns.push(n.event);
    }))
    .unwrap();
    assert_eq!(returns.len(), 7);
    assert!(returns.contains(&Event::Private(8)));
    assert_eq!(driver.instance(id).unwrap().retired(), 2);
    driver.session(id).unwrap().adapt(Pixel::Nv12, 9).unwrap();
    issue(sim, driver, id, Op::Refresh);
    let memory = driver.instance(id).unwrap().memory().unwrap();
    let current = memory.dpb;
    if let Some(extra) = first.dpb_extra.region(8) {
        assert!(memory.dpb_extra.region(0).unwrap().addr >= extra.addr + extra.len);
    }
    let last = previous.region(8).unwrap();
    assert!(current.region(0).unwrap().addr >= last.addr + last.len);
    driver.continue_stream(sim, id).unwrap();
    sim.advance(us(60));
    for i in 0..2 {
        assert!(sim.with_device(|m, cx| m.retire(cx, id.raw())));
        assert_eq!(
            next(sim, driver),
            Event::Retired(previous.region(i).unwrap().addr)
        );
        assert_eq!(driver.instance(id).unwrap().references(), 0x1ff);
    }
    assert_eq!(driver.instance(id).unwrap().retired(), 0);
    sim.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 128], false, 9, false));
    assert!(matches!(next(sim, driver), Event::Sequence(_)));
    issue(sim, driver, id, Op::Flush(Flush::Output));
    driver.session(id).unwrap().adapt(Pixel::Nv12, 9).unwrap();
    issue(sim, driver, id, Op::Refresh);
    assert_eq!(*driver.instance(id).unwrap().memory().unwrap(), first);
    driver.continue_stream(sim, id).unwrap();
}
#[test]
fn missing_private_return_is_fatal_outside_vp9_resize() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Nv12));
    driver.prime(&sim, id).unwrap();
    sim.with_device(|m, _| m.retain(id.raw(), 1));
    assert_eq!(
        sim.run(driver.execute(&sim, id, Op::Flush(Flush::Output), |_| {})),
        Err(Fault::Lease.into())
    );
    assert_eq!(driver.state(), State::Failed);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn flush_does_not_revoke_read_only_reference_lease() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Nv12Ubwc));
    sim.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: vec![1, 2],
                flags: Flags::DROP | Flags::READ_ONLY,
                ..Picture::default()
            },
        );
    });
    let req = stage(&sim, &mut driver, id, 0);
    driver.enqueue(&sim, id, req).unwrap();
    let Event::Input(input, ..) = next(&sim, &mut driver) else {
        panic!()
    };
    release(&mut driver, id, Port::Input, input);
    let Event::Output(ticket, _, frame) = next(&sim, &mut driver) else {
        panic!()
    };
    assert_eq!(frame.filled, 0);
    release(&mut driver, id, Port::Output, ticket);
    issue(&sim, &mut driver, id, Op::Flush(Flush::All));
    assert_eq!(held(&driver, id, Port::Output), 1);
    sim.with_device(|m, cx| m.release(cx, id.raw(), frame.address, frame.tag));
    assert_eq!(next(&sim, &mut driver), Event::Reference(ticket));
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn encoder_validates_roi_crop_and_hdr_before_dma() {
    use extra::Content as C;
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let mut setup = Setup::encoder(
        Codec::Hevc,
        Size {
            width: 130,
            height: 130,
        },
        Pixel::P010,
        Rate::new(30, 1).unwrap(),
        1_000_000,
    );
    setup.metadata = Metadata::ROI | Metadata::CROP | Metadata::HDR10_PLUS;
    assert_eq!(setup.roi_bytes(), Ok(80));
    let id = start(&sim, &mut driver, setup);
    let req = stage(&sim, &mut driver, id, 0);
    let ticket = req.input.unwrap().ticket;
    let mut view = driver.session(id).unwrap();
    let area = |map| C::Roi {
        map,
        enabled: true,
        offsets: None,
    };
    let crop = C::InputCrop([0, 0, 128, 128]);
    let mut double = record(crop);
    double.truncate(52);
    double.extend(record(crop));
    assert_eq!(
        view.write_extra(&sim, ticket, &double),
        Err(Invalid::Metadata.into())
    );
    for item in [
        C::InputCrop([0, 0, 0, 1]),
        C::InputCrop([2, 1, 130, 128]),
        C::InputCrop([u32::MAX, 2, 1, 1]),
        C::Timestamp(1),
        C::Hdr10Plus(&[1; 1025]),
        area(&[0; 79]),
        area(&[0; 81]),
        area(&[]),
        C::FrameQp([0; 5]),
        C::Raw(0xffff_ffff, &[]),
    ] {
        assert_eq!(
            view.write_extra(&sim, ticket, &record(item)),
            Err(Invalid::Metadata.into())
        );
    }
    let bounds = C::Roi {
        map: &[1; 80],
        enabled: true,
        offsets: Some([4, -6]),
    };
    let data = record(bounds);
    assert_eq!(
        view.write_extra(&sim, ticket, &data),
        Err(Invalid::Metadata.into())
    );
    view.write_extra_with_roi(&sim, ticket, &data, extra::RoiHeader::Offsets)
        .unwrap();
    let mut bytes = [0; 256];
    let mut n = 0;
    for item in [crop, area(&[8; 80]), C::Hdr10Plus(b"hdr"), C::End] {
        n += item.write(&mut bytes[n..], 1, 1).unwrap();
    }
    view.write_extra(&sim, ticket, &bytes[..n]).unwrap();
    driver.enqueue(&sim, id, req).unwrap();
    assert!(matches!(next(&sim, &mut driver), Event::Input(..)));
    sim.with_device(|m, _| assert_eq!(m.samples()[0].extra, &bytes));
    assert!(matches!(next(&sim, &mut driver), Event::Output(..)));
    release(&mut driver, id, Port::Input, ticket);
    release(&mut driver, id, Port::Output, req.output.unwrap());
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
