//! Two alternating decoder streams, one DMA ring, asynchronous retirement.
mod common;
use common::{Memory, config, fmt, id, sim};
use hw::time::{ms, us};
use q6::{
    Service,
    asm::{
        self, Boundary, Start,
        gapless::{Decoder, Track},
    },
    memory::opcodes,
    pcm,
};
use q6audio::{
    Client, Error, Fault, Gapless, GaplessEvent, Invalid, Result, State, StreamState, Transition,
};
use q6audio_model::{Fault as Inject, Model, Port};
use sim::{Sim, SimDma};
type Pair = Gapless<SimDma<Model>, 2>;
const INITIAL: u32 = 0x0001_0d67;
const TRAILING: u32 = 0x0001_0d68;
const REJECT: Error = Error::Device(Fault::Status(42));
const LAST: Boundary = Boundary {
    last: true,
    ..Boundary::PCM
};
fn pair(s: &Sim<Model>) -> Pair {
    Pair::new(s.alloc(4096, 4096), id().session(), 192).unwrap()
}
fn mp3() -> Track {
    Track {
        decoder: Decoder::Mp3(48_000),
        topology: 0,
        bits: 24,
        low_latency: false,
        initial: 2112,
        trailing: 41,
    }
}
fn pcm(channels: u8) -> Track {
    Track {
        decoder: Decoder::Pcm(
            pcm::Version::V5,
            pcm::Format {
                channels: pcm::Channels::standard(channels, false).unwrap(),
                ..fmt()
            },
        ),
        ..mp3()
    }
}
fn count(s: &Sim<Model>, op: u32) -> usize {
    s.with_device(|m, _| m.requests.iter().filter(|r| r.header.opcode == op).count())
}
fn event(s: &Sim<Model>, c: &mut Client<'_, '_, Port<'_>>, p: &mut Pair) -> Result<GaplessEvent> {
    let n = c.receive(s)?.unwrap();
    let event = p.complete(s, c.channel(), n)?.unwrap();
    assert_eq!(p.complete(s, c.channel(), n), Ok(None));
    Ok(event)
}
fn ready(s: &Sim<Model>, c: &mut Client<'_, '_, Port<'_>>, p: &mut Pair) {
    s.run(p.open(s, c, mp3())).unwrap();
    s.run(p.run(s, c, Start::Immediate)).unwrap();
    s.run(p.next(s, c, mp3())).unwrap();
}
#[test]
fn overlap_render_with_dma_then_reuse_both_ids() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let mut p = pair(&s);
    s.run(p.open(&s, &mut c, pcm(2))).unwrap();
    let handle = p.handle().unwrap();
    s.run(p.run(&s, &mut c, Start::Immediate)).unwrap();
    s.with_device(|m, _| {
        m.config().hold_rendered = true;
        m.config().hold_data = true;
        let remote = m.streams[&id().port()];
        assert!(remote.gapless);
        assert_eq!(remote.trim, [2112, 41]);
    });
    let first = p.try_write(&s, &mut c, &[1; 192], LAST).unwrap().unwrap();
    assert!(p.try_write(&s, &mut c, &[2; 4], Boundary::PCM).is_err());
    let next = Track {
        initial: 13,
        trailing: 0,
        ..pcm(1)
    };
    s.run(p.next(&s, &mut c, next)).unwrap();
    assert_eq!(c.channel().owned(), 1);
    assert_eq!(p.other_track(), Some(next));
    let id2 = p.alternate().id();
    assert_eq!((id2.session(), id2.number()), (id().session(), 2));
    assert!(p.try_advance(&s, &mut c).is_err());
    s.with_device(|m, _| {
        assert_eq!(m.streams[&id2.port()].trim, [13, 0]);
        m.release(0);
    });
    assert!(matches!(event(&s,&mut c,&mut p),Ok(GaplessEvent::Buffer(d)) if d.tag==first));
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Waiting));
    assert!(s.run(p.promote(&s, &mut c, None)).is_err());
    s.with_device(|m, _| {
        assert_eq!(m.held(), 2);
        m.release(1);
        m.config().hold_data = false;
        m.config().hold_rendered = false;
        let marker = m.requests.last().unwrap();
        assert_eq!(marker.payload.len(), 32);
        assert_eq!(&marker.payload[12..], &[0; 20]);
        assert_eq!(m.output.len(), 192);
    });
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Marker));
    assert_eq!(p.transition(), Transition::Ready);
    s.run(p.promote(&s, &mut c, None)).unwrap();
    assert_eq!(p.session().id(), id2);
    assert_eq!(p.transition(), Transition::Retiring);
    assert!(s.run(p.retire(&s, &mut c)).is_err());
    assert!(s.run(p.next(&s, &mut c, pcm(2))).is_err());
    let second = p.try_write(&s, &mut c, &[2; 2], LAST).unwrap().unwrap();
    assert_eq!(second.slot, first.slot);
    assert_ne!(second.token, first.token);
    s.with_device(|m, _| m.release(0));
    assert!(matches!(event(&s,&mut c,&mut p),Ok(GaplessEvent::Buffer(d)) if d.tag==second));
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Rendered));
    assert_eq!(p.transition(), Transition::Retired);
    s.run(p.retire(&s, &mut c)).unwrap();
    assert_eq!(p.transition(), Transition::Idle);
    s.run(p.next(&s, &mut c, pcm(2))).unwrap();
    assert_eq!(p.alternate().id(), id());
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Waiting));
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Rendered));
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Marker));
    s.run(p.promote(&s, &mut c, None)).unwrap();
    s.run(p.retire(&s, &mut c)).unwrap();
    assert_eq!(p.session().id(), id());
    assert_eq!(p.handle(), Some(handle));
    assert!(p.try_write(&s, &mut c, &[3; 2], LAST).is_err());
    p.try_write(&s, &mut c, &[3; 4], LAST).unwrap().unwrap();
    assert!(matches!(
        event(&s, &mut c, &mut p),
        Ok(GaplessEvent::Buffer(_))
    ));
    s.run(p.drain(&s, &mut c)).unwrap();
    assert_eq!(p.session().state(), StreamState::Drained);
    s.run(p.close(&s, &mut c)).unwrap();
    assert!(p.into_buffer().is_ok());
    assert_eq!(count(&s, opcodes(Service::Asm)[0]), 1);
    s.with_device(|m, _| {
        assert!(m.streams.is_empty());
        assert_eq!(&m.output[192..], &[2, 2, 3, 3, 3, 3]);
    });
    parent.stop(&s).unwrap();
}
#[test]
fn precise_retry_through_eos_marker_and_control_rejections() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let mut p = pair(&s);
    ready(&s, &mut c, &mut p);
    s.with_device(|m, _| m.inject_on(asm::ASM_DATA_CMD_EOS, Inject::Blocked));
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Idle));
    s.with_device(|m, _| m.inject_on(asm::ASM_DATA_CMD_WRITE_V2, Inject::Blocked));
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Marker));
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Rendered));
    assert!(s.run(p.cancel_next(&s, &mut c)).is_err());
    assert!(p.try_write(&s, &mut c, &[2; 2], LAST).is_err());
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Waiting));
    assert_eq!(p.try_advance(&s, &mut c), Ok(Transition::Waiting));
    assert_eq!(count(&s, asm::ASM_DATA_CMD_EOS), 1);
    assert_eq!(count(&s, asm::ASM_DATA_CMD_WRITE_V2), 1);
    assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Marker));
    s.with_device(|m, _| m.inject(Inject::Reject(42)));
    assert_eq!(s.run(p.promote(&s, &mut c, None)), Err(REJECT));
    assert_eq!(p.transition(), Transition::Ready);
    assert_eq!(p.session().id(), id());
    s.run(p.promote(&s, &mut c, None)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Reject(42)));
    assert_eq!(s.run(p.retire(&s, &mut c)), Err(REJECT));
    let tag = p
        .try_write(&s, &mut c, &[1; 27], Boundary::PCM)
        .unwrap()
        .unwrap();
    s.run(p.retire(&s, &mut c)).unwrap();
    assert!(matches!(event(&s,&mut c,&mut p),Ok(GaplessEvent::Buffer(d)) if d.tag==tag));
    s.run(p.close(&s, &mut c)).unwrap();
}
#[test]
fn cancelled_linux_hold_counts_only_remaining_duration() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let mut p = pair(&s);
    let slow = Track {
        decoder: Decoder::Mp3(8_000),
        ..mp3()
    };
    s.run(p.open(&s, &mut c, slow)).unwrap();
    s.run(p.run(&s, &mut c, Start::Immediate)).unwrap();
    s.run(p.next(&s, &mut c, mp3())).unwrap();
    p.try_advance(&s, &mut c).unwrap();
    event(&s, &mut c, &mut p).unwrap();
    event(&s, &mut c, &mut p).unwrap();
    let start = s.now();
    assert_eq!(s.run_within(ms(95), p.promote(&s, &mut c, None)), None);
    assert_eq!(p.transition(), Transition::Ready);
    assert_eq!(c.channel().state(), State::Running);
    s.run(p.promote(&s, &mut c, None)).unwrap();
    assert_eq!(s.now().since(start), ms(163));
    s.run(p.close(&s, &mut c)).unwrap();
}

#[test]
fn reject_before_dma_and_restart_only_unconfirmed_configuration() {
    let s = sim();
    for session in [0, 255] {
        assert!(Pair::new(s.alloc(4096, 4096), session, 128).is_err());
    }
    assert!(Pair::with_stride(s.alloc(4096, 4096), 1, 128, 152).is_err());
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let mut p = pair(&s);
    for t in [
        Track {
            decoder: Decoder::Mp3(0),
            ..mp3()
        },
        Track { bits: 8, ..mp3() },
    ] {
        assert!(s.run(p.open(&s, &mut c, t)).is_err());
    }
    assert_eq!(count(&s, opcodes(Service::Asm)[0]), 0);
    s.with_device(|m, _| m.inject(Inject::Reject(42)));
    assert_eq!(s.run(p.open(&s, &mut c, pcm(2))), Err(REJECT));
    s.run(p.close(&s, &mut c)).unwrap();
    s.with_device(|m, _| m.inject_on(TRAILING, Inject::Reject(42)));
    assert_eq!(s.run(p.open(&s, &mut c, pcm(2))), Err(REJECT));
    assert_eq!(p.session().state(), StreamState::Open);
    assert!(s.run(p.open(&s, &mut c, pcm(1))).is_err());
    s.run(p.open(&s, &mut c, pcm(2))).unwrap();
    assert_eq!(count(&s, INITIAL), 1);
    assert_eq!(count(&s, TRAILING), 2);
    assert_eq!(count(&s, asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2), 1);
    assert!(s.run(p.next(&s, &mut c, mp3())).is_err());
    assert!(
        s.run(p.next(
            &s,
            &mut c,
            Track {
                topology: 1,
                ..pcm(1)
            }
        ))
        .is_err()
    );
    s.with_device(|m, _| m.inject_on(asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, Inject::Reject(42)));
    assert_eq!(s.run(p.next(&s, &mut c, pcm(1))), Err(REJECT));
    assert!(s.run(p.next(&s, &mut c, pcm(2))).is_err());
    s.run(p.next(&s, &mut c, pcm(1))).unwrap();
    assert_eq!(count(&s, asm::ASM_STREAM_CMD_OPEN_WRITE_V3), 2);
    s.run(p.cancel_next(&s, &mut c)).unwrap();
    assert_eq!(p.other_track(), None);
    s.run(p.run(&s, &mut c, Start::Immediate)).unwrap();
    s.run(p.pause(&s, &mut c)).unwrap();
    s.run(p.run(&s, &mut c, Start::Immediate)).unwrap();
    s.run(p.drain(&s, &mut c)).unwrap();
    s.run(p.close(&s, &mut c)).unwrap();
}
#[test]
fn marker_and_eos_rejections_need_explicit_abort() {
    for op in [asm::ASM_DATA_CMD_EOS, asm::ASM_DATA_CMD_WRITE_V2] {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut link = Port(&s);
        let mut c = parent.bind(&mut link);
        let mut p = pair(&s);
        ready(&s, &mut c, &mut p);
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(42)));
        p.try_advance(&s, &mut c).unwrap();
        if op == asm::ASM_DATA_CMD_WRITE_V2 {
            assert_eq!(event(&s, &mut c, &mut p), Ok(GaplessEvent::Rendered));
        }
        assert_eq!(event(&s, &mut c, &mut p), Err(REJECT));
        assert_eq!(p.transition(), Transition::Failed);
        assert!(s.run(p.promote(&s, &mut c, None)).is_err());
        s.with_device(|m, _| m.inject_after(asm::ASM_STREAM_CMD_CLOSE, 1, Inject::Reject(42)));
        assert_eq!(s.run(p.close(&s, &mut c)), Err(REJECT));
        assert!(p.handle().is_some());
        assert!(s.run(p.next(&s, &mut c, mp3())).is_err());
        s.with_device(|m, _| m.inject_on(opcodes(Service::Asm)[2], Inject::Reject(42)));
        assert_eq!(s.run(p.close(&s, &mut c)), Err(REJECT));
        s.run(p.close(&s, &mut c)).unwrap();
        assert_eq!(count(&s, asm::ASM_STREAM_CMD_CLOSE), 3);
        assert_eq!(count(&s, opcodes(Service::Asm)[2]), 2);
        assert_eq!(c.channel().owned(), 0);
    }
}
#[test]
fn matching_token_does_not_override_wrong_route_epoch_or_address() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let mut p = pair(&s);
    ready(&s, &mut c, &mut p);
    s.with_device(|m, _| m.inject_on(asm::ASM_DATA_CMD_WRITE_V2, Inject::Address));
    p.try_advance(&s, &mut c).unwrap();
    let eos = c.receive(&s).unwrap().unwrap();
    let marker = c.receive(&s).unwrap().unwrap();
    assert!(matches!(
        p.complete(&s, c.channel(), marker),
        Err(Error::Device(Fault::Payload(q6::Error::Address)))
    ));
    for i in 0..4 {
        let mut bad = eos;
        match i {
            0 => bad.header.source.port += 1,
            1 => bad.generation += 1,
            2 => bad.header.kind = apr::Kind::Sequential,
            _ => bad.header.opcode = asm::ASM_DATA_EVENT_RENDERED_EOS_V2,
        }
        assert!(p.complete(&s, c.channel(), bad).is_err());
    }
    let mut stale = eos;
    stale.header.token = 0;
    assert_eq!(p.complete(&s, c.channel(), stale), Ok(None));
    assert_eq!(
        p.complete(&s, c.channel(), eos),
        Ok(Some(GaplessEvent::Rendered))
    );
    assert_eq!(p.transition(), Transition::Waiting);
    assert!(s.run(p.promote(&s, &mut c, None)).is_err());
    assert!(s.run(p.retire(&s, &mut c)).is_err());
    s.run(p.close(&s, &mut c)).unwrap();
}
#[test]
fn cancelled_publications_retain_one_mapping_through_reset() {
    for (op, skip) in [
        (opcodes(Service::Asm)[0], 0),
        (asm::ASM_STREAM_CMD_OPEN_WRITE_V3, 1),
        (INITIAL, 0),
        (TRAILING, 1),
        (asm::ASM_SESSION_CMD_RUN_V2, 1),
        (asm::ASM_STREAM_CMD_CLOSE, 0),
        (opcodes(Service::Asm)[2], 0),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut link = Port(&s);
        let mut p = pair(&s);
        s.with_device(|m, _| m.inject_after(op, skip, Inject::Missing));
        assert!(
            s.run_within(us(70), async {
                let mut c = parent.bind(&mut link);
                p.open(&s, &mut c, mp3()).await.unwrap();
                p.run(&s, &mut c, Start::Immediate).await.unwrap();
                p.next(&s, &mut c, mp3()).await.unwrap();
                p.try_advance(&s, &mut c).unwrap();
                event(&s, &mut c, &mut p).unwrap();
                event(&s, &mut c, &mut p).unwrap();
                p.promote(&s, &mut c, None).await.unwrap();
                p.retire(&s, &mut c).await.unwrap();
                p.close(&s, &mut c).await.unwrap();
            })
            .is_none()
        );
        assert_eq!(parent.state(), State::Failed);
        let mut p = p.into_buffer().err().unwrap();
        assert_eq!(p.recover(&s, &parent), Err(Error::Invalid(Invalid::Peer)));
        s.with_device(|m, _| m.reset());
        parent.after_reset(&s).unwrap();
        p.recover(&s, &parent).unwrap();
        assert_eq!(p.transition(), Transition::Idle);
        assert_eq!(p.track(), None);
        assert_eq!(p.other_track(), None);
        assert!(p.into_buffer().is_ok());
    }
}
fn exercise(at: usize) -> (usize, Result<()>) {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.attach(config());
    let mut link = Port(&s);
    let mut p = pair(&s);
    s.with_device(|m, _| m.vanish_at(at));
    let r = s
        .run_within(ms(100), async {
            let mut c = parent.bind(&mut link);
            c.start(&s).await?;
            p.open(&s, &mut c, pcm(2)).await?;
            p.run(&s, &mut c, Start::Immediate).await?;
            p.try_write(&s, &mut c, &[1; 144], LAST)?.unwrap();
            p.next(&s, &mut c, pcm(1)).await?;
            event(&s, &mut c, &mut p)?;
            p.try_advance(&s, &mut c)?;
            event(&s, &mut c, &mut p)?;
            event(&s, &mut c, &mut p)?;
            p.promote(&s, &mut c, None).await?;
            p.try_write(&s, &mut c, &[2; 96], LAST)?.unwrap();
            p.retire(&s, &mut c).await?;
            event(&s, &mut c, &mut p)?;
            p.drain(&s, &mut c).await?;
            p.close(&s, &mut c).await?;
            parent.stop(&s)
        })
        .unwrap();
    (s.with_device(|m, _| m.accesses), r)
}
#[test]
fn removal() {
    let (accesses, r) = exercise(usize::MAX);
    r.unwrap();
    println!("{accesses} gapless packet accesses");
    for at in 1..=accesses {
        assert_eq!(exercise(at), (at, Err(Error::Gone)));
    }
}
