//! Tagged ASM DMA and resource handback under real protocol ordering.
mod common;
use common::{Memory, fmt, id, open, sim};
use hw::{Kind, time::us};
use q6::{
    Direction, Service,
    asm::{self, Boundary, Gain, Operation, Performance, Start, Timestamp, codec},
    memory::opcodes,
    pcm,
};
use q6audio::{Error, Fault, Invalid, Payload, State, Stream, StreamState};
use q6audio_model::{Fault as Inject, Port};
#[test]
fn playback_out_of_order_and_duplicate_completions() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    s.with_device(|m, _| m.config().hold_data = true);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    s.run(stream.pcm(&s, &mut client, open(Direction::Playback), fmt()))
        .unwrap();
    assert_eq!(stream.session().state(), StreamState::Ready);
    let first = stream
        .try_write(&s, &mut client, &[1; 128], Boundary::PCM)
        .unwrap()
        .unwrap();
    let second = stream
        .try_write(&s, &mut client, &[2; 64], Boundary::PCM)
        .unwrap()
        .unwrap();
    assert_eq!(
        stream.try_write(&s, &mut client, &[3; 4], Boundary::PCM),
        Ok(None)
    );
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    assert_eq!(stream.occupied(), 2);
    s.with_device(|m, _| {
        assert_eq!(m.held(), 2);
        m.release(1);
    });
    let notice = client.receive(&s).unwrap().unwrap();
    let done = stream
        .complete(&s, client.channel(), notice)
        .unwrap()
        .unwrap();
    assert_eq!((done.tag, done.status, done.bytes), (second, 0, 64));
    let third = stream
        .try_write(&s, &mut client, &[3; 4], Boundary::PCM)
        .unwrap()
        .unwrap();
    assert_eq!(second.slot, third.slot);
    assert_ne!(second.token, third.token);
    assert_eq!(stream.complete(&s, client.channel(), notice), Ok(None));
    assert_eq!(stream.occupied(), 2);
    s.with_device(|m, _| {
        m.release(0);
        m.release(0);
    });
    for tag in [first, third] {
        let notice = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            stream
                .complete(&s, client.channel(), notice)
                .unwrap()
                .unwrap()
                .tag,
            tag
        );
    }
    assert_eq!(stream.occupied(), 0);
    s.run(stream.control().drain(&s, &mut client, false))
        .unwrap();
    assert_eq!(stream.session().state(), StreamState::Drained);
    s.run(stream.close(&s, &mut client)).unwrap();
    assert!(stream.into_buffer().is_ok());
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.output, [[1; 128].as_slice(), &[2; 64], &[3; 4]].concat());
        assert_eq!(m.maps.len(), 0);
        assert_eq!(m.streams.len(), 0);
    });
}
#[test]
fn capture_metadata_and_explicit_slot_release() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream =
        Stream::<_, 1>::new(s.alloc(4096, 4096), id(), Direction::Capture, 128).unwrap();
    let mut cfg = open(Direction::Capture);
    cfg.metadata = true;
    cfg.absolute = true;
    s.run(stream.pcm(&s, &mut client, cfg, fmt())).unwrap();
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    let input: Vec<_> = (1..=80).collect();
    s.with_device(|m, _| m.input.extend(&input));
    s.advance(us(133));
    let tag = stream.try_read(&s, &mut client).unwrap().unwrap();
    assert_eq!(stream.capture(tag), Err(Error::Invalid(Invalid::Slot)));
    let notice = client.receive(&s).unwrap().unwrap();
    let done = stream
        .complete(&s, client.channel(), notice)
        .unwrap()
        .unwrap();
    assert_eq!(done.tag, tag);
    assert_eq!(done.bytes, 80);
    let meta = done.capture.unwrap();
    assert_eq!(
        (meta.offset, meta.frames, meta.timestamp),
        (32, 1, Some(133))
    );
    let frame = stream.frame(tag, 0).unwrap();
    assert_eq!((frame.offset, frame.bytes, frame.samples), (32, 80, 20));
    assert!(stream.frame(tag, 1).is_err());
    let mut bytes = [0x55; 96];
    assert_eq!(stream.copy(tag, 0, &mut bytes), Ok(80));
    assert_eq!(&bytes[..80], input);
    assert_eq!(&bytes[80..], &[0x55; 16]);
    assert_eq!(stream.copy(tag, 79, &mut bytes), Ok(1));
    assert_eq!(bytes[0], 80);
    assert_eq!(
        stream.copy(tag, 81, &mut bytes),
        Err(Error::Invalid(Invalid::Range))
    );
    assert_eq!(stream.try_read(&s, &mut client), Ok(None));
    stream.release(tag).unwrap();
    assert!(stream.release(tag).is_err());
    let next = stream.try_read(&s, &mut client).unwrap().unwrap();
    assert_ne!(tag, next);
    assert!(stream.copy(tag, 0, &mut bytes).is_err());
    s.run(stream.close(&s, &mut client)).unwrap();
    assert_eq!(stream.occupied(), 0);
    assert_eq!(c.owned(), 0);
}
#[test]
fn scatter_of_control_and_stream_notices() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream =
        Stream::<_, 4>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    s.run(stream.pcm(&s, &mut client, open(Direction::Playback), fmt()))
        .unwrap();
    let tag = stream
        .try_write(&s, &mut client, &[0x33; 32], Boundary::PCM)
        .unwrap()
        .unwrap();
    s.with_device(|m, _| m.notify(id(), asm::ASM_SESSION_EVENT_RX_UNDERFLOW, &[]));
    s.run(stream.control().run(&s, &mut client, Start::Delay(500)))
        .unwrap();
    s.run(stream.session().xruns(&s, &mut client, true))
        .unwrap();
    s.run(
        stream
            .session()
            .gain(&s, &mut client, false, Gain::Master(8192)),
    )
    .unwrap();
    let timing = s
        .run(stream.session().timing(&s, &mut client, Operation::Delay))
        .unwrap();
    assert_eq!(timing.first, 500);
    assert_eq!(client.channel().queued(), 2);
    let notice = client.pop().unwrap();
    assert_eq!(
        stream
            .complete(&s, client.channel(), notice)
            .unwrap()
            .unwrap()
            .tag,
        tag
    );
    assert_eq!(
        client.pop().unwrap().payload,
        Payload::Stream(asm::Event::Underrun)
    );
    assert_eq!(
        s.run(stream.flush(&s, &mut client)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(stream.control().pause(&s, &mut client)).unwrap();
    s.run(stream.control().suspend(&s, &mut client)).unwrap();
    assert_eq!(stream.session().state(), StreamState::Suspended);
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.run(stream.control().pause(&s, &mut client)).unwrap();
    s.run(stream.flush(&s, &mut client)).unwrap();
    assert_eq!(stream.session().state(), StreamState::Ready);
    s.run(stream.close(&s, &mut client)).unwrap();
}
#[test]
fn flush_quarantines_late_completion() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    s.with_device(|m, _| m.config().hold_data = true);
    let mut stream =
        Stream::<_, 1>::new(s.alloc(4096, 4096), id(), Direction::Playback, 256).unwrap();
    s.run(stream.pcm(&s, &mut client, open(Direction::Playback), fmt()))
        .unwrap();
    let old = stream
        .try_write(&s, &mut client, &[9; 128], Boundary::PCM)
        .unwrap()
        .unwrap();
    s.run(stream.flush(&s, &mut client)).unwrap();
    let new = stream
        .try_write(&s, &mut client, &[8; 128], Boundary::PCM)
        .unwrap()
        .unwrap();
    assert_eq!(new.slot, old.slot);
    s.with_device(|m, _| {
        m.release(0);
        m.release(0);
    });
    let stale = client.receive(&s).unwrap().unwrap();
    assert_eq!(stream.complete(&s, client.channel(), stale), Ok(None));
    assert_eq!(stream.occupied(), 1);
    let notice = client.receive(&s).unwrap().unwrap();
    assert_eq!(
        stream
            .complete(&s, client.channel(), notice)
            .unwrap()
            .unwrap()
            .tag,
        new
    );
    s.run(stream.close(&s, &mut client)).unwrap();
}
#[test]
fn corrupted_capture_does_not_expose_memory() {
    for fault in [Inject::Address, Inject::Sequence, Inject::Size] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut client = c.bind(&mut port);
        let mut stream =
            Stream::<_, 1>::new(s.alloc(4096, 4096), id(), Direction::Capture, 128).unwrap();
        s.run(stream.pcm(&s, &mut client, open(Direction::Capture), fmt()))
            .unwrap();
        s.with_device(|m, _| m.inject(fault));
        let tag = stream.try_read(&s, &mut client).unwrap().unwrap();
        let notice = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            stream
                .complete(&s, client.channel(), notice)
                .unwrap_err()
                .kind(),
            Kind::Device
        );
        assert!(stream.copy(tag, 0, &mut [0; 128]).is_err());
        assert_eq!(stream.occupied(), 1);
        assert_eq!(stream.try_read(&s, &mut client), Ok(None));
        s.run(stream.flush(&s, &mut client)).unwrap();
        assert_eq!(stream.occupied(), 0);
        s.run(stream.close(&s, &mut client)).unwrap();
    }
}
#[test]
fn rejected_and_backpressured_dma() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Capture, 128).unwrap();
    s.run(stream.pcm(&s, &mut client, open(Direction::Capture), fmt()))
        .unwrap();
    s.with_device(|m, _| {
        m.config().busy = 1;
        m.inject(Inject::Reject(12));
    });
    assert_eq!(stream.try_read(&s, &mut client), Ok(None));
    assert_eq!(stream.occupied(), 0);
    let tag = stream.try_read(&s, &mut client).unwrap().unwrap();
    let notice = client.receive(&s).unwrap().unwrap();
    let done = stream
        .complete(&s, client.channel(), notice)
        .unwrap()
        .unwrap();
    assert_eq!((done.tag, done.status, done.bytes), (tag, 12, 0));
    assert_eq!(done.capture, None);
    assert_eq!(stream.occupied(), 0);
    s.run(stream.close(&s, &mut client)).unwrap();
}
#[test]
fn handle_survives_partial_open_and_unmap_failure() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    let cfg = open(Direction::Playback);
    s.with_device(|m, _| m.inject_on(asm::ASM_STREAM_CMD_OPEN_WRITE_V3, Inject::Reject(7)));
    let err = s.run(stream.open(&s, &mut c.bind(&mut port), cfg));
    assert_eq!(err, Err(Error::Device(Fault::Status(7))));
    let handle = stream.handle().unwrap();
    assert!(!stream.session().active());
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    let mut client = c.bind(&mut port);
    s.run(stream.pcm(&s, &mut client, cfg, fmt())).unwrap();
    assert_eq!(stream.handle(), Some(handle));
    s.with_device(|m, _| m.inject_on(opcodes(Service::Asm)[2], Inject::Reject(12)));
    assert_eq!(
        s.run(stream.close(&s, &mut client)),
        Err(Error::Device(Fault::Status(12)))
    );
    assert_eq!(stream.session().state(), StreamState::Closed);
    assert_eq!(stream.handle(), Some(handle));
    let mut stream = stream.into_buffer().err().unwrap();
    s.run(stream.close(&s, &mut client)).unwrap();
    assert_eq!(c.owned(), 0);
    assert!(stream.into_buffer().is_ok());
}
#[test]
fn cancelled_map_retains_the_entire_buffer() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    s.with_device(|m, _| m.inject(Inject::Missing));
    assert!(
        s.run_within(
            us(40),
            stream.open(&s, &mut c.bind(&mut port), open(Direction::Playback))
        )
        .is_none()
    );
    assert_eq!(c.state(), State::Failed);
    let mut stream = stream.into_buffer().err().unwrap();
    assert!(stream.recover(&s, &c).is_err());
    assert_eq!(s.with_device(|m, _| m.maps.len()), 1);
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    stream.recover(&s, &c).unwrap();
    assert!(stream.into_buffer().is_ok());
}
#[test]
fn gapless_compressed_decoder() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 512).unwrap();
    let cfg = asm::Open {
        media: codec::MP3,
        gapless: true,
        performance: Performance::Legacy,
        ..open(Direction::Playback)
    };
    s.run(stream.open(&s, &mut client, cfg)).unwrap();
    s.run(stream.session().trim(&s, &mut client, true, 24))
        .unwrap();
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    let boundary = Boundary {
        timestamp: Timestamp::Time(0x1_0000_0007),
        frame: true,
        last: true,
    };
    stream
        .try_write(&s, &mut client, &[1; 77], boundary)
        .unwrap()
        .unwrap();
    s.run(stream.session().trim(&s, &mut client, false, 8))
        .unwrap();
    s.run(stream.control().drain(&s, &mut client, true))
        .unwrap();
    let notice = client.pop().unwrap();
    assert_eq!(
        stream
            .complete(&s, client.channel(), notice)
            .unwrap()
            .unwrap()
            .bytes,
        77
    );
    assert_eq!(s.with_device(|m, _| m.output.len()), 77);
    s.run(stream.close(&s, &mut client)).unwrap();
}
#[test]
fn reject_invalid_dma_layout_before_publication() {
    let s = sim();
    let dir = Direction::Playback;
    assert!(Stream::<_, 0>::new(s.alloc(4096, 4096), id(), dir, 64).is_err());
    assert!(Stream::<_, 65>::new(s.alloc(8192, 4096), id(), dir, 64).is_err());
    assert!(Stream::<_, 2>::new(s.alloc(128, 4096), id(), dir, 64).is_err());
    assert!(Stream::<_, 2>::new(s.alloc(4096, 4096), id(), dir, usize::MAX).is_err());
    assert!(Stream::<_, 2>::with_stride(s.alloc(4096, 4096), id(), dir, 32, 33).is_err());
    let mut stream = Stream::<_, 2>::new(s.alloc(4096, 4096), id(), dir, 127).unwrap();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    assert_eq!(
        s.run(stream.pcm(&s, &mut client, open(dir), fmt())),
        Err(Error::Invalid(Invalid::Period))
    );
    assert!(
        s.run(stream.open(&s, &mut client, open(Direction::Capture)))
            .is_err()
    );
    let bad = asm::Open {
        media: pcm::Version::V2.id(),
        ..open(dir)
    };
    let invalid = pcm::Format {
        bits: 32,
        word: 32,
        ..fmt()
    };
    assert!(s.run(stream.pcm(&s, &mut client, bad, invalid)).is_err());
    assert_eq!(s.with_device(|m, _| m.requests.len()), 2);
}

#[test]
fn stale_port_is_rejected_before_playback_dma_access() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    s.run(stream.pcm(&s, &mut c.bind(&mut port), open(Direction::Playback), fmt()))
        .unwrap();
    let mut replacement = ipc_model::Boot::new(Port(&s), 0);
    s.clear_trace();
    assert_eq!(
        stream.try_write(
            &s,
            &mut c.bind(&mut replacement),
            &[0x44; 64],
            Boundary::PCM
        ),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, probe::Record::Dma(_)))
    );
    assert_eq!(stream.occupied(), 0);
    assert!(stream.recover(&s, &c).is_err());
    c.after_reset(&s).unwrap();
    stream.recover(&s, &c).unwrap();
}

#[test]
fn aptx_requires_accepted_rate_and_address_before_playback() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    let address = bt_hci::BdAddr::from_msb([0xaa, 0x81, 0xf3, 0xd4, 0xee, 0x03]);
    s.run(stream.open(
        &s,
        &mut client,
        asm::Open {
            media: codec::APTX,
            ..open(Direction::Playback)
        },
    ))
    .unwrap();
    assert_eq!(stream.session().state(), StreamState::Open);
    assert_eq!(
        s.run(stream.aptx(&s, &mut client, 0, address)),
        Err(Error::Invalid(Invalid::Endpoint))
    );
    for op in [
        asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2,
        asm::ASM_STREAM_CMD_SET_ENCDEC_PARAM,
    ] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(7)));
        assert_eq!(
            s.run(stream.aptx(&s, &mut client, 48_000, address)),
            Err(Error::Device(Fault::Status(7)))
        );
        assert_eq!(stream.session().state(), StreamState::Open);
        assert!(
            stream
                .try_write(&s, &mut client, &[3; 77], Boundary::PCM)
                .is_err()
        );
        s.with_device(|m, _| {
            let remote = m.streams[&id().port()];
            assert_eq!(
                remote.aptx_rate,
                (op == asm::ASM_STREAM_CMD_SET_ENCDEC_PARAM).then_some(48_000)
            );
            assert_eq!(remote.aptx_address, None);
            assert_eq!(m.output.len(), 0);
        });
    }
    s.run(stream.aptx(&s, &mut client, 44_100, address))
        .unwrap();
    s.with_device(|m, _| {
        let remote = m.streams[&id().port()];
        assert_eq!(remote.aptx_rate, Some(44_100));
        assert_eq!(remote.aptx_address, Some(address.0));
    });
    assert_eq!(stream.session().state(), StreamState::Ready);
    assert!(
        stream
            .try_write(&s, &mut client, &[3; 77], Boundary::PCM)
            .unwrap()
            .is_some()
    );
    assert_eq!(
        s.run(stream.aptx(&s, &mut client, 48_000, address)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    let reply = client
        .receive(&s)
        .unwrap()
        .or_else(|| client.pop())
        .unwrap();
    stream
        .complete(&s, client.channel(), reply)
        .unwrap()
        .unwrap();
    s.run(stream.close(&s, &mut client)).unwrap();
    s.with_device(|m, _| assert_eq!(m.output, [3; 77]));
}
#[test]
fn aptx_abandonment_keeps_buffers_pinned_until_reset() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut stream =
        Stream::<_, 1>::new(s.alloc(4096, 4096), id(), Direction::Playback, 64).unwrap();
    let address = bt_hci::BdAddr::from_msb([1, 2, 3, 4, 5, 6]);
    for op in [
        asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2,
        asm::ASM_STREAM_CMD_SET_ENCDEC_PARAM,
    ] {
        let mut client = c.bind(&mut port);
        s.run(stream.open(
            &s,
            &mut client,
            asm::Open {
                media: codec::APTX,
                ..open(Direction::Playback)
            },
        ))
        .unwrap();
        s.with_device(|m, _| m.inject_on(op, Inject::Missing));
        assert!(
            s.run_within(us(40), stream.aptx(&s, &mut client, 48_000, address))
                .is_none()
        );
        assert_eq!(stream.session().state(), StreamState::Open);
        assert!(stream.handle().is_some());
        assert_eq!(c.state(), State::Failed);
        assert!(stream.recover(&s, &c).is_err());
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        stream.recover(&s, &c).unwrap();
        s.run(c.bind(&mut port).start(&s)).unwrap();
    }
    assert!(stream.into_buffer().is_ok());
}
#[test]
fn aac_program_configuration_is_scoped_to_the_playback_decoder() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let aac = codec::Aac {
        framing: 3,
        object: 2,
        channels: 0,
        rate: 44_100,
    };
    for (media, dir) in [
        (codec::AAC, Direction::Capture),
        (codec::MP3, Direction::Playback),
        (codec::AAC, Direction::Playback),
    ] {
        let mut stream = Stream::<_, 1>::new(s.alloc(4096, 4096), id(), dir, 256).unwrap();
        s.run(stream.open(&s, &mut client, asm::Open { media, ..open(dir) }))
            .unwrap();
        assert!(
            s.run(stream.aptx(&s, &mut client, 48_000, bt_hci::BdAddr::ANY))
                .is_err()
        );
        let result =
            s.run(stream.configure(&s, &mut client, asm::Format::AacPce(aac, 13, &[7, 0xff]), 0));
        let accepted = media == codec::AAC && dir == Direction::Playback;
        assert_eq!(result.is_ok(), accepted);
        s.with_device(|m, _| assert_eq!(m.streams[&id().port()].pce_bits, accepted.then_some(13)));
        s.run(stream.close(&s, &mut client)).unwrap();
    }
}
