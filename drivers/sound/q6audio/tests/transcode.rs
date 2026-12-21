//! Memory input and output on a single ASM stream.
mod common;
use common::{Memory, fmt, id, sim};
use hw::{dma::HostDma, time::us};
use q6::{
    Direction::{Capture, Playback},
    Service,
    asm::{
        self, Boundary, Bridge, Format, Link, Start,
        codec::{Aac, Codec},
    },
    memory::opcodes,
    pcm::Version,
};
use q6audio::{Error, Fault, Invalid, State, StreamState, Transcoder};
use q6audio_model::{Fault as Inject, Model, Port};
use sim::{DMA_BASE, Sim, SimDma};

fn pcm() -> Format<'static> {
    Format::Pcm(Version::V2, fmt())
}
fn memory(input: u32, output: u32, descriptor: bool) -> Link {
    Link {
        stream: id(),
        bridge: Bridge::Memory(input, output, descriptor),
        bits: 16,
        topology: asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
    }
}
fn effects() -> Link {
    memory(Version::V2.id(), Version::V2.id(), true)
}
type Pair = Transcoder<SimDma<Model>, SimDma<Model>, 2, 1>;
fn buffers(s: &Sim<Model>, link: Link) -> Pair {
    Pair::new(link, s.alloc(4096, 4096), 192, s.alloc(4096, 4096), 224).unwrap()
}

#[test]
fn no_aliases_or_invalid_banks() {
    let host = |offset| HostDma::new([0; 4096], DMA_BASE.offset(offset));
    for (input, write, output, read) in [
        (0, 128, 0, 128),
        (0, 128, 4096, 24),
        (0, 0, 4096, 128),
        (0, 128, 4097, 128),
        (0, 4096, 4096, 128),
        (0, 128, 4096, 8192),
    ] {
        assert!(
            Transcoder::<_, _, 2, 1>::new(effects(), host(input), write, host(output), read)
                .is_err()
        );
    }
    let bad = Link {
        bridge: Bridge::Loopback,
        ..effects()
    };
    assert!(Transcoder::<_, _, 2, 1>::new(bad, host(0), 128, host(4096), 128).is_err());
    let good =
        Transcoder::<_, _, 2, 1>::with_stride(effects(), host(0), 96, 160, host(4096), 96, 224)
            .unwrap();
    assert!(good.into_buffers().is_ok());
}
#[test]
fn independent_queues_and_reverse_completions() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pair = buffers(&s, effects());
    s.run(pair.pcm(&s, &mut client, fmt(), fmt())).unwrap();
    assert_ne!(pair.handle(Playback), pair.handle(Capture));
    assert_eq!(client.channel().owned(), 2);
    s.run(pair.control().run(&s, &mut client, Start::Immediate))
        .unwrap();
    s.with_device(|m, _| {
        let cfg = m.streams[&id().port()];
        assert_eq!(cfg.link, Some(effects()));
        assert_eq!((cfg.format, cfg.encoded), (Some(fmt()), Some(fmt())));
        m.config().hold_data = true;
        m.input.extend([0x45; 100]);
    });
    let a = pair
        .try_write(&s, &mut client, &[1; 192], Boundary::PCM)
        .unwrap()
        .unwrap();
    let b = pair.try_read(&s, &mut client).unwrap().unwrap();
    let last = pair
        .try_write(&s, &mut client, &[2; 48], Boundary::PCM)
        .unwrap()
        .unwrap();
    assert_eq!(a.slot, b.slot);
    assert_ne!(a.token, b.token);
    assert_ne!(last.slot, a.slot);
    assert_eq!(pair.try_read(&s, &mut client), Ok(None));
    assert_eq!(
        pair.try_write(&s, &mut client, &[4; 4], Boundary::PCM),
        Ok(None)
    );
    assert_eq!(pair.occupied(Playback), 2);
    s.with_device(|m, _| {
        assert_eq!(m.held(), 3);
        assert_eq!(&m.output[..192], &[1; 192]);
        assert_eq!(&m.output[192..], &[2; 48]);
    });
    for (i, (dir, tag)) in [(Playback, last), (Capture, b), (Playback, a)]
        .into_iter()
        .enumerate()
    {
        s.with_device(|m, _| m.release(2 - i));
        let notice = client.receive(&s).unwrap().unwrap();
        let (side, done) = pair
            .complete(&s, client.channel(), notice)
            .unwrap()
            .unwrap();
        assert_eq!((side, done.tag), (dir, tag));
        assert_eq!(pair.complete(&s, client.channel(), notice), Ok(None));
    }
    assert_eq!(pair.occupied(Capture), 1);
    assert_eq!(pair.occupied(Playback), 0);
    assert_eq!(pair.frame(b, 0).unwrap().samples, 25);
    assert!(pair.copy(a, 0, &mut [0; 100]).is_err());
    let mut dst = [0x90; 100];
    assert_eq!(pair.copy(b, 4, &mut dst), Ok(96));
    assert_eq!(&dst[..96], &[0x45; 96]);
    assert_eq!(&dst[96..], &[0x90; 4]);
    pair.release(b).unwrap();
    assert!(pair.capture(b).is_err());
    s.run(pair.close(&s, &mut client)).unwrap();
    assert!(pair.into_buffers().is_ok());
    ctrl.stop(&s).unwrap();
}
#[test]
fn decoder_and_encoder_configuration_in_both_directions() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let aac = Aac {
        framing: 0,
        object: 2,
        rate: 48_000,
        channels: 2,
    };
    for (direction, codec) in [
        (Playback, Codec::Aac(aac)),
        (Capture, Codec::AacEncoder(aac, 128_000)),
    ] {
        let (input, output, raw) = if direction == Playback {
            (codec.id(), Version::V2.id(), Capture)
        } else {
            (Version::V2.id(), codec.id(), Playback)
        };
        let mut pair = buffers(&s, memory(input, output, true));
        assert!(s.run(pair.pcm(&s, &mut client, fmt(), fmt())).is_err());
        assert_eq!(pair.handle(Playback), None);
        s.run(pair.open(&s, &mut client)).unwrap();
        assert_eq!(pair.session().state(), StreamState::Open);
        assert!(
            s.run(pair.control().run(&s, &mut client, Start::Immediate))
                .is_err()
        );
        assert!(pair.try_read(&s, &mut client).is_err());
        assert!(
            s.run(pair.configure(&s, &mut client, raw, Format::Codec(codec), 0))
                .is_err()
        );
        let frames = u32::from(direction == Capture);
        if frames != 0 {
            for n in [10, u32::MAX] {
                assert_eq!(
                    s.run(pair.configure(&s, &mut client, direction, Format::Codec(codec), n)),
                    Err(Error::Invalid(Invalid::Period))
                );
            }
        }
        s.run(pair.configure(&s, &mut client, direction, Format::Codec(codec), frames))
            .unwrap();
        assert_eq!(pair.session().state(), StreamState::Open);
        s.run(pair.configure(&s, &mut client, raw, pcm(), 0))
            .unwrap();
        s.run(pair.control().run(&s, &mut client, Start::Immediate))
            .unwrap();
        pair.try_write(&s, &mut client, &[9; 88], Boundary::PCM)
            .unwrap()
            .unwrap();
        pair.try_read(&s, &mut client).unwrap().unwrap();
        s.run(pair.control().pause(&s, &mut client)).unwrap();
        s.run(pair.flush(&s, &mut client)).unwrap();
        assert_eq!(pair.occupied(Playback) + pair.occupied(Capture), 0);
        for _ in 0..2 {
            let n = client.pop().unwrap();
            assert_eq!(pair.complete(&s, client.channel(), n), Ok(None));
        }
        s.run(pair.close(&s, &mut client)).unwrap();
    }
}
#[test]
fn malformed_notice_cannot_free_either_bank() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pair = buffers(&s, effects());
    s.run(pair.pcm(&s, &mut client, fmt(), fmt())).unwrap();
    let tx = pair
        .try_write(&s, &mut client, &[0; 32], Boundary::PCM)
        .unwrap()
        .unwrap();
    let rx = pair.try_read(&s, &mut client).unwrap().unwrap();
    let a = client.receive(&s).unwrap().unwrap();
    let b = client.receive(&s).unwrap().unwrap();
    for idx in 0..8 {
        let mut notice = b;
        match idx {
            0 => notice.header.source.domain ^= 1,
            1 => notice.header.source.service ^= 1,
            2 => notice.header.source.port ^= 1,
            3 => notice.header.destination.domain ^= 1,
            4 => notice.header.token = tx.token,
            5 => notice.header.kind = apr::Kind::Sequential,
            6 => notice.header.opcode = a.header.opcode,
            _ => notice.payload = a.payload,
        }
        assert!(pair.complete(&s, client.channel(), notice).is_err());
        assert_eq!(pair.occupied(Capture) + pair.occupied(Playback), 2);
    }
    pair.complete(&s, client.channel(), b).unwrap().unwrap();
    pair.complete(&s, client.channel(), a).unwrap().unwrap();
    pair.release(rx).unwrap();
    s.with_device(|m, _| m.inject(Inject::Reject(12)));
    let tag = pair.try_read(&s, &mut client).unwrap().unwrap();
    let n = client.receive(&s).unwrap().unwrap();
    let (dir, done) = pair.complete(&s, client.channel(), n).unwrap().unwrap();
    assert_eq!(
        (dir, done.status, done.tag, done.bytes),
        (Capture, 12, tag, 0)
    );
    assert_eq!(pair.occupied(Capture), 0);
    s.run(pair.close(&s, &mut client)).unwrap();
}
#[test]
fn partial_registration_and_teardown_retries() {
    let [map, _, unmap] = opcodes(Service::Asm);
    for (op, skip, owned) in [
        (map, 0, 0),
        (map, 1, 1),
        (asm::ASM_STREAM_CMD_OPEN_READWRITE_V2, 0, 2),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut ctrl = mem.start(&s);
        let mut port = Port(&s);
        let mut client = ctrl.bind(&mut port);
        let mut pair = buffers(&s, effects());
        s.with_device(|m, _| m.inject_after(op, skip, Inject::Reject(2)));
        assert_eq!(
            s.run(pair.open(&s, &mut client)),
            Err(Error::Device(Fault::Status(2)))
        );
        assert_eq!(client.channel().owned(), owned);
        s.run(pair.open(&s, &mut client)).unwrap();
        assert_eq!(client.channel().owned(), 2);
        s.with_device(|m, _| assert_eq!(m.maps.len(), 2));
        s.with_device(|m, _| m.inject_on(asm::ASM_STREAM_CMD_CLOSE, Inject::Reject(7)));
        assert!(s.run(pair.close(&s, &mut client)).is_err());
        assert!(pair.session().active());
        s.with_device(|m, _| m.inject_after(unmap, 1, Inject::Reject(12)));
        assert!(s.run(pair.close(&s, &mut client)).is_err());
        assert_eq!(client.channel().owned(), 1);
        assert_eq!(pair.handle(Capture), None);
        assert!(!pair.session().active());
        let mut pair = pair.into_buffers().err().unwrap();
        s.run(pair.close(&s, &mut client)).unwrap();
        assert!(pair.into_buffers().is_ok());
        assert_eq!(client.channel().owned(), 0);
    }
}
#[test]
fn bad_pcm_geometry_preflight_and_late_rejection() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pair = buffers(&s, effects());
    let mut bad = fmt();
    bad.word = 32;
    assert!(s.run(pair.pcm(&s, &mut client, fmt(), bad)).is_err());
    assert_eq!(client.channel().owned(), 0);
    s.with_device(|m, _| m.inject_on(asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, Inject::Reject(2)));
    assert!(s.run(pair.pcm(&s, &mut client, fmt(), fmt())).is_err());
    assert_eq!(pair.session().state(), StreamState::Open);
    assert!(pair.try_read(&s, &mut client).is_err());
    s.run(pair.configure(&s, &mut client, Playback, pcm(), 0))
        .unwrap();
    assert_eq!(pair.session().state(), StreamState::Ready);
    pair.try_read(&s, &mut client).unwrap().unwrap();
    assert!(
        s.run(pair.configure(&s, &mut client, Capture, pcm(), 0))
            .is_err()
    );
    s.run(pair.close(&s, &mut client)).unwrap();
}
#[test]
fn cancelled_map_before_delivery_can_be_retired() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pair = buffers(&s, effects());
    s.with_device(|m, _| m.config().busy = 10);
    assert!(s.run_within(us(30), pair.open(&s, &mut client)).is_none());
    assert_eq!(client.channel().state(), State::Running);
    assert_eq!(client.channel().owned(), 0);
    let mut pair = pair.into_buffers().err().unwrap();
    s.run(pair.open(&s, &mut client)).unwrap();
    s.run(pair.close(&s, &mut client)).unwrap();
    assert!(pair.into_buffers().is_ok());
}
#[test]
fn lost_second_map_retains_both_banks_until_reset() {
    let s = sim();
    let mut mem = Memory::default();
    let mut ctrl = mem.start(&s);
    let mut port = Port(&s);
    let mut client = ctrl.bind(&mut port);
    let mut pair = buffers(&s, effects());
    s.with_device(|m, _| m.inject_after(opcodes(Service::Asm)[0], 1, Inject::Missing));
    assert!(s.run_within(us(30), pair.open(&s, &mut client)).is_none());
    assert_eq!(client.channel().state(), State::Failed);
    assert_eq!(client.channel().owned(), 1);
    s.with_device(|m, _| assert_eq!(m.maps.len(), 2));
    let mut pair = pair.into_buffers().err().unwrap();
    assert!(s.run(pair.close(&s, &mut client)).is_err());
    assert!(pair.recover(&s, &ctrl).is_err());
    s.with_device(|m, _| m.reset());
    ctrl.after_reset(&s).unwrap();
    pair.recover(&s, &ctrl).unwrap();
    assert!(pair.into_buffers().is_ok());
}
