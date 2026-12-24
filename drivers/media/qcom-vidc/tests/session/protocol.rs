//! Interleaved completions, malformed firmware traffic and ring boundaries.
use super::*;
use hw::BusAddr;
use qcom_vidc::{Change, Quantizers, Unsupported, transport::Queue};
use vidc_hfi::{Buffer, EventId, property};

fn post(sim: &World, packet: &[u32]) {
    sim.with_device(|m, cx| assert!(m.post(cx, false, packet)));
}
fn field(sim: &World, queue: Queue, index: usize) -> BusAddr {
    let base = sim.with_device(|m, _| m.reg(r::QTBL_ADDR));
    BusAddr(u64::from(base) + (queue.header() + index * 4) as u64)
}
#[test]
fn multi_session_progress_routes_every_notice_and_rejects_stale_ids() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let a = driver.register(instance(&sim, encoder())).unwrap();
    let b = driver
        .register(instance(&sim, decoder(Pixel::Nv12Ubwc)))
        .unwrap();
    assert_eq!(
        driver.register(instance(&sim, encoder())),
        Err(Invalid::Capacity.into())
    );
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        let first = driver.issue(&sim, a, op).unwrap();
        let second = driver.issue(&sim, b, op).unwrap();
        assert!(second.sequence() > first.sequence());
        let mut side = Vec::new();
        sim.run(driver.wait_for(&sim, second, |n| side.push(n)))
            .unwrap();
        assert_eq!(
            side,
            [qcom_vidc::Notice {
                id: Some(a),
                event: Event::Complete(first, op)
            }]
        );
        assert_eq!(
            sim.run(driver.wait_for(&sim, first, |_| {})),
            Err(Invalid::Token.into())
        );
    }
    let frame = stage(&sim, &mut driver, b, 0);
    driver.enqueue(&sim, b, frame).unwrap();
    sim.with_device(|m, _| {
        m.inject(Faults {
            reject: Some((Opcode::Suspend, Status::SESSION_INVALID_PARAMETER)),
            ..Faults::default()
        });
    });
    let mut side = Vec::new();
    assert_eq!(
        sim.run(driver.execute(&sim, a, Op::Pause, |n| side.push(n))),
        Err(Fault::Firmware(Status::SESSION_INVALID_PARAMETER).into())
    );
    assert_eq!(driver.instance(a).unwrap().phase(), Phase::Failed);
    assert_eq!(driver.instance(b).unwrap().phase(), Phase::Running);
    assert_eq!(driver.state(), State::Running);
    assert_eq!(side.len(), 2);
    assert!(side.iter().all(|n| n.id == Some(b)));
    assert_eq!(driver.session(a).err(), Some(Invalid::State.into()));
    post(&sim, &[16, MessageId::Stop as u32, a.raw(), 0]);
    assert_eq!(next(&sim, &mut driver), Event::Discarded(MessageId::Stop));
    issue(&sim, &mut driver, a, Op::Abort);
    let old = driver.unregister(a).unwrap();
    let fresh = driver.register(old).unwrap();
    assert_ne!(fresh, a);
    assert_eq!(driver.instance(a).err(), Some(Invalid::Session.into()));
    driver.unregister(fresh).unwrap();
    driver
        .session(b)
        .unwrap()
        .frames(Port::Input)
        .release(frame.input.unwrap().ticket)
        .unwrap();
    driver
        .session(b)
        .unwrap()
        .frames(Port::Output)
        .release(frame.output.unwrap())
        .unwrap();
    finish(&sim, &mut driver, b);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn votes_are_checked_before_admission_and_bitrate_updates() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    sim.run(driver.scale(&sim, &mut power)).unwrap();
    let id = driver.register(instance(&sim, encoder())).unwrap();
    for op in [Op::Open, Op::Configure, Op::Load] {
        issue(&sim, &mut driver, id, op);
    }
    assert_eq!(driver.issue(&sim, id, Op::Start), Err(Invalid::Rate.into()));
    let required = sim.run(driver.scale(&sim, &mut power)).unwrap();
    assert_eq!(required, driver.vote());
    issue(&sim, &mut driver, id, Op::Start);
    assert_eq!(
        driver.change(&sim, id, Change::Bitrate(30_000_000)),
        Err(Invalid::Rate.into())
    );
    assert_eq!(driver.instance(id).unwrap().setup(), &encoder());
    assert_eq!(
        sim.run(driver.boost(&sim, &mut power)).unwrap(),
        cfg().policy.maximum().unwrap()
    );
    driver
        .change(&sim, id, Change::Bitrate(30_000_000))
        .unwrap();
    let new = sim.run(driver.scale(&sim, &mut power)).unwrap();
    assert!(new.bandwidth > required.bandwidth);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn warnings_do_not_fail_a_healthy_session() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, encoder());
    for (kind, args, value) in [
        (
            EventId::Session,
            [Status::SESSION_UPSCALE_NOT_SUPPORTED.0, 7],
            Event::Warning(Status::SESSION_UPSCALE_NOT_SUPPORTED, 7),
        ),
        (EventId::LtrUseFailed, [4, 5], Event::LongTerm([4, 5])),
        (EventId::Property, [8, 9], Event::Property([8, 9])),
    ] {
        post(
            &sim,
            &[
                24,
                MessageId::Event as u32,
                id.raw(),
                kind as u32,
                args[0],
                args[1],
            ],
        );
        assert_eq!(next(&sim, &mut driver), value);
    }
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Running);
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn sequence_requirement_overrides_a_false_sufficiency_claim() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Nv12));
    post(
        &sim,
        &[
            60,
            MessageId::Event as u32,
            id.raw(),
            EventId::Sequence as u32,
            0x0100_0001,
            1,
            property::CONFIG_BUFFER_REQUIREMENTS,
            Buffer::Output as u32,
            0x0080_0000,
            4096,
            4,
            4,
            4,
            0,
            4096,
        ],
    );
    assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
    issue(&sim, &mut driver, id, Op::Flush(Flush::Output));
    assert_eq!(
        sim.run(driver.execute(&sim, id, Op::Refresh, |_| {})),
        Err(Invalid::Workspace.into())
    );
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Failed);
    assert_eq!(driver.continue_stream(&sim, id), Err(Invalid::State.into()));
    issue(&sim, &mut driver, id, Op::Abort);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn failed_negotiation_keeps_the_core_running() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    for (contiguous, count, expected) in [
        (true, 1, Error::Unsupported(Unsupported::Feature)),
        (false, 12, Error::Invalid(Invalid::Capacity)),
    ] {
        let id = driver.register(instance(&sim, encoder())).unwrap();
        issue(&sim, &mut driver, id, Op::Open);
        sim.with_device(|m, _| {
            let input = m
                .requirements()
                .iter_mut()
                .find(|r| r.kind == Buffer::Input)
                .unwrap();
            input.contiguous = contiguous;
            input.actual = count;
        });
        assert_eq!(
            sim.run(driver.execute(&sim, id, Op::Configure, |_| {})),
            Err(expected)
        );
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Failed);
        assert_eq!(driver.state(), State::Running);
        issue(&sim, &mut driver, id, Op::Abort);
        driver.unregister(id).unwrap();
    }
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn malformed_control_responses_are_terminal() {
    for (words, expected) in [
        (vec![8, u32::MAX], Fault::Packet(vidc_hfi::Error::Unknown)),
        (
            vec![8, MessageId::Get as u32],
            Fault::Packet(vidc_hfi::Error::Length),
        ),
        (vec![16, MessageId::Start as u32, 37, 0], Fault::Session(37)),
        (
            vec![12, MessageId::Ping as u32, 3],
            Fault::Unexpected(MessageId::Ping),
        ),
        (
            vec![
                24,
                MessageId::Event as u32,
                0,
                EventId::Fatal as u32,
                Status::SYS_NOC_ERROR.0,
                1,
            ],
            Fault::Firmware(Status::SYS_NOC_ERROR),
        ),
    ] {
        let sim = world();
        let mut buf = [0; SCRATCH_WORDS];
        let (mut driver, mut power) = active(&sim, &mut buf);
        post(&sim, &words);
        assert_eq!(driver.poll(&sim), Err(expected.into()));
        assert_eq!(driver.state(), State::Failed);
        ended(&sim, &mut driver, &mut power);
    }
}
#[test]
fn corrupt_headers_and_peer_motion_cannot_escape_queues() {
    for (queue, index, bad) in [
        (Queue::Message, 0, 0),
        (Queue::Message, 1, 0x200),
        (Queue::Message, 2, 0x0101_0002),
        (Queue::Message, 3, u32::MAX),
        (Queue::Message, 4, 4),
        (Queue::Message, 8, 2),
        (Queue::Message, 9, 2),
        (Queue::Message, 12, 32),
        (Queue::Message, 13, transport::WORDS),
        (Queue::Command, 13, transport::WORDS),
        (Queue::Command, 12, 0),
        (Queue::Debug, 13, u32::MAX),
    ] {
        let sim = world();
        let mut buf = [0; SCRATCH_WORDS];
        let (mut driver, mut power) = active(&sim, &mut buf);
        // Synchronize the observed command consumer before rolling it back.
        if queue == Queue::Command {
            driver.ping(&sim, 3).unwrap();
            assert_eq!(next(&sim, &mut driver), Event::Pong(3));
        }
        let at = field(&sim, queue, index);
        sim.with_bus(|bus| bus.write_u32_le(at, bad));
        let result = match queue {
            Queue::Message => driver.poll(&sim).map(|_| ()),
            Queue::Command => driver.ping(&sim, 8),
            Queue::Debug => driver.debug(&sim, &mut []).map(|_| ()),
        };
        assert_eq!(result, Err(Fault::Ring.into()), "{queue:?} {index}");
        assert_eq!(driver.state(), State::Failed);
        ended(&sim, &mut driver, &mut power);
    }
}
#[test]
fn bad_frame_address_tag_length_and_plane_preserve_device_ownership() {
    let source = encoder;
    let packet = || decoder(Pixel::Nv12Ubwc);
    for (setup, word, bad) in [
        (source(), 4, 0x7fff_f000),
        (source(), 5, 0x7fff_f000),
        (packet(), 6, 0),
        (packet(), 7, 0),
        (source(), 8, 512),
        (source(), 9, 64),
    ] {
        let sim = world();
        let mut buf = [0; SCRATCH_WORDS];
        let (mut driver, mut power) = active(&sim, &mut buf);
        let id = start(&sim, &mut driver, setup);
        let request = stage(&sim, &mut driver, id, 0);
        driver.enqueue(&sim, id, request).unwrap();
        let ticket = request.input.unwrap().ticket;
        let addr = driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(ticket)
            .unwrap()
            .segment
            .addr;
        let mut reply = [0; 20];
        reply[..10].copy_from_slice(&[
            80,
            MessageId::Empty as u32,
            id.raw(),
            0,
            8,
            6,
            ticket.generation() as u32,
            addr.0 as u32,
            0,
            0,
        ]);
        reply[word] = bad;
        post(&sim, &reply);
        assert_eq!(driver.poll(&sim), Err(Fault::Lease.into()));
        assert_eq!(driver.instance(id).unwrap().queue(Port::Input).pending(), 1);
        ended(&sim, &mut driver, &mut power);
    }
}
#[test]
fn only_the_address_counts_for_a_packet_without_data() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Nv12Ubwc));
    let mut request = stage(&sim, &mut driver, id, 0);
    let mut input = request.input.unwrap();
    input.data = video::Span::prefix(0);
    input.flags = Flags::EOS;
    request.input = Some(input);
    driver.enqueue(&sim, id, request).unwrap();
    let queue = driver.instance(id).unwrap().queue(Port::Input);
    let addr = queue.frame(input.ticket).unwrap().segment.addr;
    let mut reply = [0; 20];
    reply[..10].copy_from_slice(&[
        80,
        MessageId::Empty as u32,
        id.raw(),
        0x100_1005,
        0x21,
        0xf_9a55,
        input.ticket.generation() as u32,
        addr.0 as u32,
        0x9_a615,
        0x42,
    ]);
    post(&sim, &reply);
    let Ok(Some(Event::Input(ticket, status, done))) =
        driver.poll(&sim).map(|p| p.map(|p| p.event))
    else {
        panic!()
    };
    assert_eq!((ticket, status), (input.ticket, Status::NONE));
    assert_eq!((done.filled, done.flags), (0, Flags::EOS));
    assert_eq!(driver.instance(id).unwrap().queue(Port::Input).pending(), 0);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn unsolicited_output_domain_and_metadata_errors() {
    for (word, bad) in [
        (3, 1),
        (4, 7),
        (8, Flags::EXTRA.0),
        (12, u32::MAX),
        (13, 4097),
        (14, 4097),
        (21, 999),
        (24, 1024),
    ] {
        let sim = world();
        let mut buf = [0; SCRATCH_WORDS];
        let (mut driver, mut power) = active(&sim, &mut buf);
        let id = start(&sim, &mut driver, decoder(Pixel::Nv12Ubwc));
        let request = stage(&sim, &mut driver, id, 0);
        driver.enqueue(&sim, id, request).unwrap();
        let ticket = request.output.unwrap();
        let addr = driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(ticket)
            .unwrap()
            .segment
            .addr;
        let mut reply = [0; 26];
        reply[0] = 104;
        reply[1] = MessageId::Fill as u32;
        reply[2] = id.raw();
        reply[12] = 4096;
        reply[21] = ticket.generation() as u32;
        reply[23] = addr.0 as u32;
        reply[word] = bad;
        if word == 4 {
            // It counts only for a picture.
            reply[13] = 1;
        }
        post(&sim, &reply);
        assert_eq!(driver.poll(&sim), Err(Fault::Lease.into()));
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Output).pending(),
            1
        );
        ended(&sim, &mut driver, &mut power);
    }
}
#[test]
fn debug_reports_missed_interrupts_and_idle() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    sim.with_device(|m, cx| {
        assert!(m.report(cx, 17, 0xdead_beef_9000, b"firmware diagnostics"));
        m.inject(Faults {
            mute: true,
            ..Faults::default()
        });
    });
    assert!(!sim.irq_asserted());
    let mut data = [0; 8];
    let report = driver.debug(&sim, &mut data).unwrap().unwrap();
    assert_eq!(report.kind, Some(17));
    assert_eq!(report.timestamp, 0xdead_beef_9000);
    assert_eq!((report.bytes, report.total), (8, 20));
    assert_eq!(data, *b"firmware");
    assert_eq!(driver.debug(&sim, &mut data), Ok(None));
    post(&sim, &[8, MessageId::Idle as u32]);
    assert_eq!(next(&sim, &mut driver), Event::Idle);
    driver.ping(&sim, 0xdead_beef).unwrap();
    sim.advance(us(50));
    assert!(!sim.irq_asserted());
    assert_eq!(next(&sim, &mut driver), Event::Pong(0xdead_beef));
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn sufficient_sequence_full_ring_keeps_a_retryable_continue() {
    let s = world();
    s.set_tracing(false);
    let mut buf = [0; SCRATCH_WORDS];
    let (mut d, mut p) = active(&s, &mut buf);
    let dec = start(&s, &mut d, decoder(Pixel::Nv12Ubwc));
    let enc = start(&s, &mut d, encoder());
    for _ in 0..(transport::WORDS - 1) / 11 {
        d.change(&s, enc, Change::Quantizers(Quantizers { i: 5, p: 7, b: 9 }))
            .unwrap();
    }
    s.with_device(|m, cx| m.sequence(cx, dec.raw(), [128, 128], false, 3, true));
    let event = d.poll(&s).unwrap().unwrap().event;
    assert!(matches!(event, Event::Sequence(_)));
    assert_eq!(d.instance(dec).unwrap().phase(), Phase::Prepared);
    assert_eq!(d.prime(&s, dec), Err(Invalid::State.into()));
    assert_eq!(d.continue_stream(&s, dec), Err(Invalid::Full.into()));
    assert_eq!(d.instance(dec).unwrap().phase(), Phase::Prepared);
    s.advance(us(80));
    s.with_device(|m, _| {
        assert!(m.awaiting_continue(dec.raw()));
        m.clear_commands();
    });
    d.continue_stream(&s, dec).unwrap();
    s.advance(us(80));
    assert_eq!(d.instance(dec).unwrap().phase(), Phase::Running);
    s.with_device(|m, _| {
        assert!(!m.awaiting_continue(dec.raw()));
        assert_eq!(m.commands().len(), 1);
        assert_eq!(m.commands()[0].opcode, Opcode::Continue);
    });
    finish(&s, &mut d, dec);
    finish(&s, &mut d, enc);
    ended(&s, &mut d, &mut p);
}

#[test]
fn full_ring_command_wrap_and_backpressure() {
    let sim = world();
    sim.set_tracing(false);
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, encoder());
    sim.with_device(|m, _| m.clear_commands());
    let command = Change::Quantizers(Quantizers { i: 5, p: 7, b: 9 });
    let count = (transport::WORDS - 1) / 11;
    for _ in 0..count {
        driver.change(&sim, id, command).unwrap();
    }
    assert_eq!(driver.change(&sim, id, command), Err(Invalid::Full.into()));
    let tx = field(&sim, Queue::Command, 9);
    assert_eq!(sim.with_bus(|bus| bus.read_u32_le(tx)), 1);
    sim.advance(us(100));
    assert!(sim.irq_asserted());
    sim.with_device(|m, _| {
        assert_eq!(m.commands().len(), count as usize);
        assert!(m.commands().iter().all(|queue| queue.fields
            == [
                id.raw(),
                1,
                property::CONFIG_VENC_FRAME_QP,
                0x9_0705,
                0xff,
                7,
                0,
                0,
                0
            ]));
        m.clear_commands();
    });
    driver.change(&sim, id, command).unwrap();
    assert_eq!(sim.with_bus(|bus| bus.read_u32_le(tx)), 0);
    driver.ping(&sim, 42).unwrap();
    assert_eq!(next(&sim, &mut driver), Event::Pong(42));
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
#[test]
fn full_ring_message_and_debug_wrap_reissues_producer_interrupt() {
    let sim = world();
    sim.set_tracing(false);
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, encoder());
    // Advance in legal messages, leaving one free dword for a 3-word reply.
    let mut count = transport::WORDS as usize - 2;
    let mut packets = 0;
    while count != 0 {
        let n = count.min(SCRATCH_WORDS);
        let mut words = vec![0; n];
        words[..6].copy_from_slice(&[
            4 * n as u32,
            MessageId::Event as u32,
            id.raw(),
            EventId::Property as u32,
            packets,
            0,
        ]);
        post(&sim, &words);
        packets += 1;
        count -= n;
    }
    driver.ping(&sim, 7).unwrap();
    sim.advance(us(50));
    let tx = field(&sim, Queue::Message, 9);
    assert_eq!(sim.with_bus(|bus| bus.read_u32_le(tx)), 1);
    for i in 0..packets {
        assert_eq!(next(&sim, &mut driver), Event::Property([i, 0]));
    }
    assert_eq!(next(&sim, &mut driver), Event::Pong(7));
    assert_eq!(sim.with_bus(|bus| bus.read_u32_le(tx)), 0);
    let bytes = vec![0x42; 12 * 1024 - 27];
    let mut dst = vec![0; bytes.len()];
    for i in 0..70 {
        assert!(sim.with_device(|m, cx| m.report(cx, 7, i, &bytes)));
        let report = driver.debug(&sim, &mut dst).unwrap().unwrap();
        assert_eq!(report.timestamp, i);
        assert_eq!(dst, bytes);
    }
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn nine_bit_components_negotiate_ten_bit_surfaces() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let id = start(&sim, &mut driver, decoder(Pixel::Tp10Ubwc));
    for (packed, depth) in [
        (1, [9, 8]),
        (1 << 16, [8, 9]),
        (2 << 16 | 1, [9, 10]),
        (2, [10, 8]),
    ] {
        post(
            &sim,
            &[
                36,
                MessageId::Event as u32,
                id.raw(),
                EventId::Sequence as u32,
                0x0100_0001,
                1,
                property::PARAM_VDEC_PIXEL_BITDEPTH,
                2,
                packed,
            ],
        );
        let Event::Sequence(seq) = next(&sim, &mut driver) else {
            panic!()
        };
        assert_eq!(seq.depth, Some(depth));
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Running);
        sim.advance(us(60));
        assert!(!sim.with_device(|m, _| m.awaiting_continue(id.raw())));
    }
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}

#[test]
fn geometry_growth_rechecks_the_current_vote() {
    let sim = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut driver, mut power) = active(&sim, &mut buf);
    let setup = decoder(Pixel::Nv12Ubwc);
    let next_size = Size {
        width: 128,
        height: 800,
    };
    let next_bytes = setup.pixel.surface(next_size, false).unwrap().allocation;
    sim.with_device(|m, _| {
        m.requirements()
            .iter_mut()
            .find(|r| r.kind == Buffer::Output)
            .unwrap()
            .bytes = next_bytes;
    });
    let mut room = setup;
    room.size = next_size;
    let instance = qcom_vidc::Instance::new(instance(&sim, room).into_storage(), setup).unwrap();
    let id = driver.register(instance).unwrap();
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        issue(&sim, &mut driver, id, op);
    }
    let small = sim.run(driver.scale(&sim, &mut power)).unwrap();
    sim.with_device(|m, cx| m.sequence(cx, id.raw(), [128, 800], false, 4, true));
    assert!(matches!(next(&sim, &mut driver), Event::Sequence(_)));
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changed);
    assert_eq!(driver.instance(id).unwrap().setup().size, setup.size);
    issue(&sim, &mut driver, id, Op::Flush(Flush::Output));
    driver
        .session(id)
        .unwrap()
        .adapt(Pixel::Nv12Ubwc, 4)
        .unwrap();
    issue(&sim, &mut driver, id, Op::Refresh);
    assert_eq!(driver.continue_stream(&sim, id), Err(Invalid::Rate.into()));
    let enough = sim.run(driver.scale(&sim, &mut power)).unwrap();
    assert!(enough.bandwidth > small.bandwidth);
    driver.continue_stream(&sim, id).unwrap();
    finish(&sim, &mut driver, id);
    ended(&sim, &mut driver, &mut power);
}
