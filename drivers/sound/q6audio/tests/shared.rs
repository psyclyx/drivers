//! PCM rings, cursor ordering, underflow, overflow and shared ownership.
mod common;
use common::{Memory, fmt, id, sim};
use hw::{DmaBuffer, time::ms};
use proptest::prelude::*;
use q6::{
    Direction,
    asm::{self, Performance, Start},
};
use q6audio::{Error, Fault, Invalid, SharedFormat, SharedStream, State, Wait};
use q6audio_model::{Fault as Inject, Port};

fn format() -> SharedFormat<'static> {
    SharedFormat {
        performance: Performance::LowLatency,
        topology: asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
        format: fmt(),
        bytes: 128,
        watermarks: &[32, 64, 96],
    }
}
#[test]
fn pull_prefill_and_wrap_then_underflow() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream = SharedStream::new(
        id(),
        Direction::Playback,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    s.run(stream.open(&s, &mut client, format())).unwrap();
    assert_eq!(stream.available(), 128);
    assert_eq!(
        stream.read(&s, client.channel(), &mut [0; 4]),
        Err(Error::Invalid(Invalid::Direction))
    );
    assert_eq!(
        stream.write(&s, client.channel(), &[1; 5]),
        Err(Error::Invalid(Invalid::Range))
    );
    assert_eq!(stream.write(&s, client.channel(), &[1; 92]), Ok(92));
    assert_eq!(stream.offset(), 92);
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| m.advance(cx, id(), 76, 1200));
    let p = s.run(stream.position(&s, client.channel())).unwrap();
    assert_eq!(
        (p.advanced, p.available, p.lost, p.late),
        (76, 112, 0, false)
    );
    assert_eq!(stream.write(&s, client.channel(), &[2; 116]), Ok(112));
    assert_eq!(stream.offset(), 76);
    assert_eq!(stream.write(&s, client.channel(), &[3; 4]), Ok(0));
    s.with_device(|m, cx| m.advance(cx, id(), 80, 1600));
    let p = s.run(stream.position(&s, client.channel())).unwrap();
    assert_eq!(
        (p.advanced, p.available, p.lost, p.late),
        (80, 80, 0, false)
    );
    s.with_device(|m, cx| {
        assert_eq!(m.output, [[1; 92].as_slice(), &[2; 64]].concat());
        m.advance(cx, id(), 64, 2600);
    });
    let p = s.run(stream.position(&s, client.channel())).unwrap();
    assert_eq!(
        (p.advanced, p.available, p.lost, p.late),
        (64, 128, 16, true)
    );
    assert_eq!(stream.offset(), 92);
    s.run(stream.close(&s, &mut client)).unwrap();
    assert_eq!(stream.available(), 0);
    assert!(stream.into_buffers().is_ok());
    c.stop(&s).unwrap();
}
#[test]
fn push_overrun_exposes_only_newest_revolution() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut stream = SharedStream::new(
        id(),
        Direction::Capture,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    s.run(stream.open(&s, &mut client, format())).unwrap();
    assert_eq!(
        stream.write(&s, client.channel(), &[1; 4]),
        Err(Error::Invalid(Invalid::Direction))
    );
    assert_eq!(stream.read(&s, client.channel(), &mut [0; 4]), Ok(0));
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        m.input.extend(0..=255);
        m.advance(cx, id(), 92, 2);
    });
    assert_eq!(
        stream
            .try_position(&s, client.channel())
            .unwrap()
            .unwrap()
            .advanced,
        92
    );
    let mut out = [0; 160];
    assert_eq!(stream.read(&s, client.channel(), &mut out[..76]), Ok(76));
    assert_eq!(&out[..76], (0..76).collect::<Vec<_>>());
    s.with_device(|m, cx| m.advance(cx, id(), 84, 400));
    let p = s.run(stream.position(&s, client.channel())).unwrap();
    assert_eq!((p.position.index, p.available, p.lost), (48, 100, 0));
    s.with_device(|m, cx| m.advance(cx, id(), 80, 800));
    let p = s.run(stream.position(&s, client.channel())).unwrap();
    assert_eq!((p.position.index, p.available, p.lost), (0, 128, 52));
    assert_eq!(stream.read(&s, client.channel(), &mut out), Ok(128));
    assert_eq!(&out[..128], (128..=255).collect::<Vec<_>>());
    assert_eq!(&out[128..], &[0; 32]);
    s.run(stream.close(&s, &mut client)).unwrap();
    assert!(stream.into_buffers().is_ok());
}
#[test]
fn invalid_cursors_do_not_advance_host_state() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let pos = s.alloc(4096, 4096);
    let address = pos.bus_addr();
    let mut stream = SharedStream::new(id(), Direction::Capture, pos, s.alloc(4096, 4096)).unwrap();
    let mut bad = format();
    bad.watermarks = &[8, 4];
    assert!(s.run(stream.open(&s, &mut client, bad)).is_err());
    assert_eq!(s.with_device(|m, _| m.requests.len()), 2);
    s.run(stream.open(&s, &mut client, format())).unwrap();
    assert_eq!(stream.try_position(&s, client.channel()), Ok(None));
    let res = s
        .run_within(ms(2), stream.position(&s, client.channel()))
        .unwrap();
    assert!(matches!(
        res,
        Err(Error::Timeout {
            waiting_for: Wait::Position,
            ..
        })
    ));
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.run(stream.control().pause(&s, &mut client)).unwrap();
    s.run(stream.control().suspend(&s, &mut client)).unwrap();
    assert_eq!(
        stream.try_position(&s, client.channel()),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(stream.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|_, cx| {
        cx.write_u32_le(address, 7);
        cx.write_u32_le(address.offset(4), 3);
    });
    assert_eq!(
        stream.try_position(&s, client.channel()),
        Err(Error::Device(Fault::Position))
    );
    assert!(stream.needs_realign());
    s.with_device(|_, cx| cx.write_u32_le(address.offset(4), 128));
    assert_eq!(
        stream.try_position(&s, client.channel()),
        Err(Error::Device(Fault::Payload(q6::Error::Field)))
    );
    assert_eq!((stream.offset(), stream.available()), (0, 0));
    assert!(stream.recover(&s, client.channel()).is_err());
    s.run(stream.close(&s, &mut client)).unwrap();
}
#[test]
fn unanswered_shared_open_holds_both_apertures() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut stream = SharedStream::new(
        id(),
        Direction::Capture,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    s.with_device(|m, _| m.inject(Inject::Reject(12)));
    assert_eq!(
        s.run(stream.open(&s, &mut c.bind(&mut port), format())),
        Err(Error::Device(Fault::Status(12)))
    );
    let (p, r) = stream.into_buffers().ok().unwrap();
    let mut stream = SharedStream::new(id(), Direction::Capture, p, r).unwrap();
    s.with_device(|m, _| m.inject(Inject::Missing));
    assert!(
        s.run(stream.open(&s, &mut c.bind(&mut port), format()))
            .is_err()
    );
    assert_eq!(c.state(), State::Failed);
    let mut stream = stream.into_buffers().err().unwrap();
    assert!(stream.recover(&s, &c).is_err());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    stream.recover(&s, &c).unwrap();
    assert!(stream.into_buffers().is_ok());
}
proptest! {
    #[test]
    fn capture_tracks_unread_suffix(bursts in prop::collection::vec((1_usize..32,0_usize..40),1..24)){
        let s=sim();let mut mem=Memory::default();let mut c=mem.start(&s);
        let mut port=Port(&s);let mut client=c.bind(&mut port);
        let mut stream=SharedStream::new(id(),Direction::Capture,s.alloc(4096,4096),s.alloc(4096,4096)).unwrap();
        s.run(stream.open(&s,&mut client,format())).unwrap();
        s.run(stream.control().run(&s,&mut client,Start::Immediate)).unwrap();
        let mut reference=std::collections::VecDeque::new();
        let mut total=0;
        for (frames,consume) in bursts{
            let n=frames*4;
            let bytes=(total..total+n).map(|i| i as u8);
            reference.extend(bytes.clone());
            s.with_device(|m,cx|{m.input.extend(bytes);m.advance(cx,id(),n,total as u64);});
            let p=s.run(stream.position(&s,client.channel())).unwrap();
            let lost=reference.len().saturating_sub(128);
            reference.drain(..lost);
            prop_assert_eq!((p.lost,p.available),(lost as u32,reference.len() as u32));
            let mut out=[0;160];
            let got=stream.read(&s,client.channel(),&mut out[..consume*4]).unwrap();
            let want=reference.len().min(consume*4);
            prop_assert_eq!(got,want);
            prop_assert_eq!(&out[..got],reference.drain(..want).collect::<Vec<_>>());
            total+=n;
        }
        s.run(stream.close(&s,&mut client)).unwrap();
    }
}

#[test]
fn shared_cursor_too_late_stays_blocked_until_flush() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pcm = SharedStream::new(
        id(),
        Direction::Capture,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    s.run(pcm.open(&s, &mut client, format())).unwrap();
    assert_eq!(pcm.period_pointer(8), Ok(None));
    for frames in [0, 33, u32::MAX] {
        assert_eq!(
            pcm.period_pointer(frames),
            Err(Error::Invalid(Invalid::Range))
        );
    }
    s.run(pcm.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| m.advance(cx, id(), 124, 900));
    s.run(pcm.position(&s, client.channel())).unwrap();
    assert_eq!(pcm.period_pointer(8), Ok(Some(24)));
    s.with_device(|m, cx| m.advance(cx, id(), 128, 1700));
    let late = s.run(pcm.position(&s, client.channel())).unwrap();
    assert_eq!(late.advanced, 0);
    assert!(late.late && pcm.needs_realign());
    assert_eq!(pcm.available(), 0);
    let mut received = [0xab; 16];
    assert_eq!(
        pcm.read(&s, client.channel(), &mut received),
        Err(Error::Invalid(Invalid::Realign))
    );
    assert_eq!(received, [0xab; 16]);
    assert_eq!(
        pcm.try_realign(&s, client.channel()),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(!s.run(pcm.position(&s, client.channel())).unwrap().late);
    assert!(pcm.needs_realign());
    s.run(pcm.control().pause(&s, &mut client)).unwrap();
    assert_eq!(
        s.run(pcm.control().run(&s, &mut client, Start::Immediate)),
        Err(Error::Invalid(Invalid::Realign))
    );
    assert_eq!(
        s.run(pcm.control().suspend(&s, &mut client)),
        Err(Error::Invalid(Invalid::Realign))
    );
    assert_eq!(s.run(pcm.flush(&s, &mut client)), Ok(Some(late.position)));
    assert!(!pcm.needs_realign());
    assert_eq!(pcm.offset(), 124);
    assert_eq!(pcm.available(), 0);
    s.run(pcm.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        m.input.extend([0x93; 16]);
        m.advance(cx, id(), 16, 300_000);
    });
    let p = s.run(pcm.position(&s, client.channel())).unwrap();
    assert!(!p.late);
    assert_eq!(pcm.read(&s, client.channel(), &mut received), Ok(16));
    assert_eq!(received, [0x93; 16]);
    s.run(pcm.close(&s, &mut client)).unwrap();
}

#[test]
fn stable_position_after_flush_is_required_before_resume() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut c = ctrl.bind(&mut port);
    let pos = s.alloc(4096, 4096);
    let address = pos.bus_addr();
    let mut pcm = SharedStream::new(id(), Direction::Playback, pos, s.alloc(4096, 4096)).unwrap();
    s.run(pcm.open(&s, &mut c, format())).unwrap();
    pcm.write(&s, c.channel(), &[7; 128]).unwrap();
    s.run(pcm.control().run(&s, &mut c, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        m.advance(cx, id(), 80, 100);
        cx.write_u32_le(address, 0);
    });
    assert_eq!(s.run(pcm.flush(&s, &mut c)), Ok(None));
    assert_eq!(pcm.session().state(), q6audio::StreamState::Ready);
    assert!(pcm.needs_realign());
    assert_eq!(
        pcm.write(&s, c.channel(), &[9; 4]),
        Err(Error::Invalid(Invalid::Realign))
    );
    assert_eq!(pcm.try_realign(&s, c.channel()), Ok(None));
    assert_eq!(
        s.run(pcm.flush(&s, &mut c)),
        Err(Error::Invalid(Invalid::State))
    );
    s.with_device(|_, cx| cx.write_u32_le(address, 1));
    assert_eq!(pcm.try_realign(&s, c.channel()).unwrap().unwrap().index, 80);
    assert_eq!(pcm.write(&s, c.channel(), &[9; 64]), Ok(64));
    s.run(pcm.control().run(&s, &mut c, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        m.advance(cx, id(), 112, 100_000);
        assert_eq!(m.output, [[7; 80].as_slice(), &[9; 64], &[0; 48]].concat());
    });
    let p = s.run(pcm.position(&s, c.channel())).unwrap();
    assert_eq!((p.lost, p.late), (48, false));
    s.run(pcm.close(&s, &mut c)).unwrap();
}

#[test]
fn rejected_flush_preserves_pcm_and_lost_completion_requires_reset() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut pcm = SharedStream::new(
        id(),
        Direction::Playback,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    {
        let mut c = ctrl.bind(&mut port);
        s.run(pcm.open(&s, &mut c, format())).unwrap();
        pcm.write(&s, c.channel(), &[0x51; 128]).unwrap();
        s.run(pcm.control().run(&s, &mut c, Start::Immediate))
            .unwrap();
        s.with_device(|m, _| m.inject_on(asm::ASM_STREAM_CMD_FLUSH, Inject::Reject(17)));
        assert_eq!(
            s.run(pcm.flush(&s, &mut c)),
            Err(Error::Device(Fault::Status(17)))
        );
        assert_eq!(pcm.session().state(), q6audio::StreamState::Paused);
        assert!(!pcm.needs_realign());
        s.run(pcm.control().run(&s, &mut c, Start::Immediate))
            .unwrap();
        s.with_device(|m, cx| {
            m.advance(cx, id(), 32, 10);
            assert_eq!(m.output, [0x51; 32]);
            m.inject_on(asm::ASM_STREAM_CMD_FLUSH, Inject::Missing);
        });
        assert!(matches!(
            s.run(pcm.flush(&s, &mut c)),
            Err(Error::Timeout { .. })
        ));
    }
    assert_eq!(ctrl.state(), State::Failed);
    assert!(pcm.recover(&s, &ctrl).is_err());
    let mut pcm = pcm.into_buffers().err().unwrap();
    s.with_device(|m, _| m.reset());
    ctrl.after_reset(&s).unwrap();
    s.run(ctrl.bind(&mut port).start(&s)).unwrap();
    assert_eq!(
        pcm.try_position(&s, &ctrl),
        Err(Error::Invalid(Invalid::Peer))
    );
    pcm.recover(&s, &ctrl).unwrap();
    let mut c = ctrl.bind(&mut port);
    s.run(pcm.open(&s, &mut c, format())).unwrap();
    assert_eq!(pcm.available(), 128);
    assert_eq!(pcm.offset(), 0);
    assert_eq!(pcm.try_position(&s, c.channel()), Ok(None));
    s.run(pcm.control().run(&s, &mut c, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        m.advance(cx, id(), 64, 7);
        assert_eq!(m.output, [0; 64]);
    });
    s.run(pcm.close(&s, &mut c)).unwrap();
    assert!(pcm.into_buffers().is_ok());
    ctrl.stop(&s).unwrap();
}

#[test]
fn watermark_crossing_includes_new_boundary_once_on_wrap() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut c = ctrl.bind(&mut port);
    let mut pcm = SharedStream::new(
        id(),
        Direction::Capture,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .unwrap();
    let mut cfg = format();
    cfg.watermarks = &[0, 8, 32, 64, 96, 100];
    s.run(pcm.open(&s, &mut c, cfg)).unwrap();
    s.run(pcm.control().run(&s, &mut c, Start::Immediate))
        .unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.watermarks(id()), Some(cfg.watermarks));
        m.advance_notifying(cx, id(), 60, 400);
        m.advance_notifying(cx, id(), 100, 905);
        m.advance_notifying(cx, id(), 128, 1500);
    });
    for expected in [8, 32, 64, 96, 100, 0, 8, 32, 64, 96, 100, 0, 8, 32] {
        let event = c.receive(&s).unwrap().unwrap();
        assert_eq!(event.stream(), Some(id()));
        assert_eq!(event.generation, c.generation());
        assert_eq!(
            event.payload,
            q6audio::Payload::Stream(asm::Event::Watermark(expected))
        );
    }
    assert_eq!(c.receive(&s).unwrap(), None);
    s.run(pcm.close(&s, &mut c)).unwrap();
    s.with_device(|m, _| assert_eq!(m.watermarks(id()), None));
}
