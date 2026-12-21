//! Live APR packets, DMA and surprise removal through the production
//! APR router, GLINK, SMEM and IPCC stack.
mod common;
use common::{Memory, config, fmt, id, open};
use hw::Kind;
use ipc::Packet;
use q6::{
    Direction, Service,
    asm::{self, Boundary, Start},
    memory::opcodes,
    pcm::Version,
};
use q6audio::{Client, Stream, Transcoder};
use q6audio_model::Model as Adsp;
use qcom_apr::{AUDIO, Controller as Router, Endpoint, Remote};
use qcom_glink_model::fixture::{self, Host, kind};

async fn playback(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    let mut pcm = Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 128).unwrap();
    pcm.pcm(s, c, open(Direction::Playback), fmt())
        .await
        .map_err(kind)?;
    pcm.control()
        .run(s, c, Start::Immediate)
        .await
        .map_err(kind)?;
    let tag = pcm
        .try_write(s, c, &[0x73; 112], Boundary::PCM)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    pcm.control().drain(s, c, false).await.map_err(kind)?;
    let notice = c.pop().ok_or(Kind::Device)?;
    let done = pcm
        .complete(s, c.channel(), notice)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    assert_eq!(done.tag, tag);
    pcm.close(s, c).await.map_err(kind)
}

async fn duplex(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    let media = Version::V2.id();
    let link = asm::Link {
        stream: id(),
        bridge: asm::Bridge::Memory(media, media, true),
        topology: 0,
        bits: 16,
    };
    let mut pcm =
        Transcoder::<_, _, 2, 3>::new(link, s.alloc(4096, 4096), 128, s.alloc(4096, 4096), 192)
            .unwrap();
    pcm.pcm(s, c, fmt(), fmt()).await.map_err(kind)?;
    pcm.control()
        .run(s, c, Start::Immediate)
        .await
        .map_err(kind)?;
    let tag = pcm
        .try_write(s, c, &[0x73; 112], Boundary::PCM)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    pcm.session()
        .timing(s, c, asm::Operation::Delay)
        .await
        .map_err(kind)?;
    let notice = c.pop().ok_or(Kind::Device)?;
    let (dir, done) = pcm
        .complete(s, c.channel(), notice)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    assert_eq!((dir, done.tag), (Direction::Playback, tag));
    let tag = pcm.try_read(s, c).map_err(kind)?.ok_or(Kind::Device)?;
    pcm.control().pause(s, c).await.map_err(kind)?;
    let notice = c.pop().ok_or(Kind::Device)?;
    let (dir, done) = pcm
        .complete(s, c.channel(), notice)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    assert_eq!((dir, done.tag), (Direction::Capture, tag));
    assert_eq!(pcm.frame(tag, 0).unwrap().bytes, 112);
    let mut samples = [0; 112];
    pcm.copy(tag, 0, &mut samples).unwrap();
    assert_eq!(samples, [0x62; 112]);
    pcm.release(tag).unwrap();
    pcm.close(s, c).await.map_err(kind)?;
    assert!(pcm.into_buffers().is_ok());
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Plan {
    Playback,
    Duplex,
    Shared,
    Bluetooth,
}

async fn shared(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    let mut pcm = q6audio::SharedStream::new(
        id(),
        Direction::Playback,
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
    )
    .map_err(kind)?;
    pcm.open(
        s,
        c,
        q6audio::SharedFormat {
            performance: asm::Performance::LowLatency,
            topology: asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
            format: fmt(),
            bytes: 128,
            watermarks: &[32, 64, 96],
        },
    )
    .await
    .map_err(kind)?;
    assert_eq!(pcm.write(s, c.channel(), &[0x73; 128]).map_err(kind)?, 128);
    pcm.control()
        .run(s, c, Start::Immediate)
        .await
        .map_err(kind)?;
    let p = pcm.position(s, c.channel()).await.map_err(kind)?;
    assert_eq!((p.advanced, p.available), (48, 48));
    let at = pcm.flush(s, c).await.map_err(kind)?.ok_or(Kind::Device)?;
    assert_eq!(at, p.position);
    assert_eq!(pcm.write(s, c.channel(), &[0x31; 64]).map_err(kind)?, 64);
    pcm.control()
        .run(s, c, Start::Immediate)
        .await
        .map_err(kind)?;
    let p = pcm.position(s, c.channel()).await.map_err(kind)?;
    assert_eq!((p.advanced, p.lost, p.late), (100, 36, false));
    pcm.close(s, c).await.map_err(kind)
}

fn stack(which: Plan) -> u64 {
    fixture::sweep(&async |s, plan| {
        fixture::exercise(s, plan, apr::AUDIO_CHANNEL, async |link| {
            let mut peer = Adsp::default();
            peer.input.extend([0x62; 112]);
            let mut remaining = if which == Plan::Duplex { 2 } else { 1 };
            let mut primed = false;
            s.with_device(|m, _| {
                m.peer.respond_with_bus(move |cx, _, packet| {
                    let reply = peer.exchange(cx, packet)?;
                    let opcode = apr::Packet::parse(packet).unwrap().header.opcode;
                    if which == Plan::Shared && opcode == asm::ASM_SESSION_CMD_RUN_V2 {
                        if primed {
                            peer.advance(cx, id(), 100, 100_000);
                            assert_eq!(
                                peer.output,
                                [[0x73; 48].as_slice(), &[0x31; 64], &[0; 36]].concat()
                            );
                        } else {
                            peer.advance(cx, id(), 48, 50);
                            primed = true;
                        }
                    }
                    if opcode == opcodes(Service::Asm)[2] {
                        remaining -= 1;
                        assert_eq!(peer.maps.len(), remaining);
                        assert_eq!(peer.streams.len(), 0);
                        assert_eq!(peer.output, [0x73; 112]);
                    }
                    Some(reply)
                });
            });
            let mut endpoints = [Endpoint::new(&AUDIO, &mut [])];
            let mut scratch = [0; 512];
            let mut router =
                Router::new(Remote::Audio, &mut endpoints, &mut scratch).map_err(kind)?;
            router.start(s).map_err(kind)?;
            let mut mem = Memory::default();
            let mut audio = mem.attach(config());
            let mut port = router.port(s, link, 0).map_err(kind)?;
            let mut c = audio.bind(&mut port);
            c.start(s).await.map_err(kind)?;
            match which {
                Plan::Bluetooth => bluetooth(s, &mut c).await?,
                Plan::Duplex => duplex(s, &mut c).await?,
                Plan::Playback => playback(s, &mut c).await?,
                Plan::Shared => shared(s, &mut c).await?,
            }
            audio.stop(s).map_err(kind)?;
            router.stop(s).map_err(kind)
        })
        .await
    })
}

#[test]
fn audit_and_removal() {
    let n = stack(Plan::Playback);
    println!("playback {n} accesses");
    assert!(n > 60);
}
#[test]
fn paired_dma_audit_and_removal() {
    let n = stack(Plan::Duplex);
    println!("paired {n} accesses");
    assert!(n > 60);
}
#[test]
fn exact_period_dma_ordering() {
    use hw::Fence;
    use probe::{DmaOp, Record};
    let s = common::sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = q6audio_model::Port(&s);
    let mut client = c.bind(&mut port);
    for dir in [Direction::Capture, Direction::Playback] {
        let mut pcm = Stream::<_, 2>::new(s.alloc(4096, 4096), id(), dir, 128).unwrap();
        s.run(pcm.pcm(&s, &mut client, open(dir), fmt())).unwrap();
        s.clear_trace();
        let tag = match dir {
            Direction::Capture => pcm.try_read(&s, &mut client),
            Direction::Playback => pcm.try_write(&s, &mut client, &[7; 128], Boundary::PCM),
        }
        .unwrap()
        .unwrap();
        let notice = client.receive(&s).unwrap().unwrap();
        pcm.complete(&s, client.channel(), notice).unwrap().unwrap();
        if dir == Direction::Capture {
            pcm.copy(tag, 0, &mut [0; 128]).unwrap();
            pcm.release(tag).unwrap();
        }
        let mapped = s
            .records()
            .into_iter()
            .map(|r| match r.record {
                Record::Dma(d) => {
                    assert_eq!((d.offset, d.len), (0, 128));
                    Ok(d.op)
                }
                Record::Fence(f) => Err(f),
                other => panic!("unexpected trace entry {other:?}"),
            })
            .collect::<Vec<_>>();
        match dir {
            Direction::Capture => assert_eq!(
                mapped,
                [
                    Ok(DmaOp::SyncForDevice),
                    Err(Fence::DmaWrite),
                    Err(Fence::DmaRead),
                    Ok(DmaOp::SyncForCpu),
                    Ok(DmaOp::Read)
                ]
            ),
            Direction::Playback => assert_eq!(
                mapped,
                [
                    Ok(DmaOp::Write),
                    Ok(DmaOp::SyncForDevice),
                    Err(Fence::DmaWrite)
                ]
            ),
        }
        s.run(pcm.close(&s, &mut client)).unwrap();
    }
}

#[test]
fn shared_dma_audit_and_removal() {
    let n = stack(Plan::Shared);
    println!("shared {n} accesses");
    assert!(n > 60);
}
async fn bluetooth(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    use q6::afe::offload::Program;
    use q6audio::bluetooth::Bluetooth;
    let enc = common::bt_encoder();
    let p = Program::encoder(
        common::bt_link(Direction::Playback, c.config().layout),
        common::iface().media,
        &enc,
        true,
    )
    .unwrap();
    let mut path = Bluetooth::new(&p);
    path.start(s, c).await.map_err(kind)?;
    assert_eq!(path.handles().len(), 2);
    path.channel_mode(s, c, 1).await.map_err(kind)?;
    path.close(s, c).await.map_err(kind)
}

#[test]
fn bluetooth_loader_and_removal() {
    let n = stack(Plan::Bluetooth);
    println!("bt removal {n} accesses");
    assert!(n > 60);
}

#[test]
fn translated_pcm_and_cancelled_unmap() {
    use hw::time::us;
    use iommu::Prot;
    use probe::Record;
    use q6audio_model::{Fault, Port};
    use qcom_dsp_dma_model::v500::{Transfer, assert_reclaimed, audio};
    use sim::DmaAccess::{Read, Write};

    const PERIOD: usize = 4096 + 128;
    let s = common::sim();
    let traffic = audio(&s, [Prot::READ, Prot::RW], |[tx, rx]| {
        let (out, input) = (tx.original(), rx.original());
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut client = c.bind(&mut port);
        let mut pcm = Stream::<_, 1>::new(tx, id(), Direction::Playback, PERIOD).unwrap();
        s.run(pcm.pcm(&s, &mut client, open(Direction::Playback), fmt()))
            .unwrap();
        let mut samples = [0x32; PERIOD];
        samples[4096..].fill(0x61);
        let tag = pcm
            .try_write(&s, &mut client, &samples, Boundary::PCM)
            .unwrap()
            .unwrap();
        let notice = client.receive(&s).unwrap().unwrap();
        let done = pcm.complete(&s, client.channel(), notice).unwrap().unwrap();
        assert_eq!(done.tag, tag);
        assert_eq!(done.bytes as usize, PERIOD);
        s.with_device(|m, _| assert_eq!(m.output, samples));
        s.clear_trace();
        s.run(pcm.close(&s, &mut client)).unwrap();
        assert_reclaimed(&s, &[out]);
        assert!(pcm.into_buffer().is_ok());

        let mut pcm = Stream::<_, 1>::new(rx, id(), Direction::Capture, PERIOD).unwrap();
        s.run(pcm.pcm(&s, &mut client, open(Direction::Capture), fmt()))
            .unwrap();
        s.with_device(|m, _| m.input.extend(samples));
        let tag = pcm.try_read(&s, &mut client).unwrap().unwrap();
        let notice = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            pcm.complete(&s, client.channel(), notice)
                .unwrap()
                .unwrap()
                .tag,
            tag
        );
        let mut got = [0; PERIOD];
        assert_eq!(pcm.copy(tag, 0, &mut got), Ok(PERIOD));
        assert_eq!(got, samples);
        pcm.release(tag).unwrap();

        s.clear_trace();
        s.with_device(|m, _| m.inject_on(opcodes(Service::Asm)[2], Fault::Missing));
        assert!(s.run_within(us(60), pcm.close(&s, &mut client)).is_none());
        assert_eq!(c.state(), q6audio::State::Failed);
        let mut pcm = pcm.into_buffer().err().unwrap();
        assert!(pcm.recover(&s, &c).is_err());
        assert!(
            !s.records()
                .iter()
                .any(|r| matches!(r.record, Record::Dma(_)))
        );
        s.with_device(|m, _| {
            assert_eq!(m.maps.len(), 0);
            m.reset();
        });
        c.after_reset(&s).unwrap();
        s.clear_trace();
        pcm.recover(&s, &c).unwrap();
        assert!(pcm.into_buffer().is_ok());
        assert_reclaimed(&s, &[input]);
    });
    assert_eq!(
        traffic,
        [
            Transfer {
                slot: 0,
                access: Read,
                offset: 0,
                bytes: 4096
            },
            Transfer {
                slot: 0,
                access: Read,
                offset: 4096,
                bytes: 128
            },
            Transfer {
                slot: 1,
                access: Write,
                offset: 0,
                bytes: 4096
            },
            Transfer {
                slot: 1,
                access: Write,
                offset: 4096,
                bytes: 128
            },
        ]
    );
}
