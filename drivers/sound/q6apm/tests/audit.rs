//! Live graphs, votes and DMA over the production GPR router, GLINK, SMEM
//! and IPCC stack, with a removal at every access.
mod common;
use audioreach::prm::{Core, Resource, clock};
use common::{Memory, PLAYBACK, PULL, RING, WRITE, config, settings};
use hw::{Fence, Kind};
use ipc::Packet;
use probe::{DmaOp, Record};
use q6apm::{BitClock, Client, Direction, Graph, Layout, Mark, SharedStream, Stream, Votes};
use q6apm_model::{Model as Adsp, Port};
use qcom_glink_model::fixture::{self, Host, kind};
use qcom_gpr::{AUDIO, Controller as Router, Endpoint, Remote};
#[derive(Clone, Copy, PartialEq, Eq)]
enum Plan {
    Periods,
    Ring,
}
async fn periods(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    let mut votes = Votes::<3>::new();
    let bit = BitClock::new(clock::PRI_MI2S_IBIT, 44100, 16, true).unwrap();
    votes.acquire(s, c, Resource::Awake).await.map_err(kind)?;
    votes.acquire_i2s(s, c, bit).await.map_err(kind)?;
    assert_eq!(votes.users(Resource::Core(Core::Codec)), 1);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 2>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 128, 4).unwrap();
    graph.open(s, c).await.map_err(kind)?;
    pcm.open(s, c).await.map_err(kind)?;
    graph.set(s, c, &settings()).await.map_err(kind)?;
    graph.prepare(s, c).await.map_err(kind)?;
    graph.start(s, c).await.map_err(kind)?;
    let tag = pcm
        .try_write(s, c, &graph, &[0x73; 112], Mark::default())
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    graph.drain(s, c, WRITE).await.map_err(kind)?;
    let notice = c.pop().ok_or(Kind::Device)?;
    let done = pcm
        .complete(s, c.channel(), notice)
        .map_err(kind)?
        .ok_or(Kind::Device)?;
    assert_eq!((done.tag, done.bytes), (tag, 112));
    graph.stop(s, c).await.map_err(kind)?;
    graph.close(s, c).await.map_err(kind)?;
    pcm.close(s, c, &graph).await.map_err(kind)?;
    votes.release_i2s(s, c, bit).await.map_err(kind)?;
    votes.release(s, c, Resource::Awake).await.map_err(kind)
}
async fn ring(s: &Host, c: &mut Client<'_, '_, impl Packet + ?Sized>) -> Result<(), Kind> {
    let mut graph = Graph::<1>::new(RING).unwrap();
    let mut pcm = SharedStream::new(
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        PULL,
        Direction::Playback,
    )
    .unwrap();
    let layout = Layout {
        bytes: 128,
        frame: 4,
        rate: 48000,
    };
    graph.open(s, c).await.map_err(kind)?;
    pcm.open(s, c, &graph, layout).await.map_err(kind)?;
    pcm.write(s, c.channel(), &[0x73; 128]).map_err(kind)?;
    graph.prepare(s, c).await.map_err(kind)?;
    graph.start(s, c).await.map_err(kind)?;
    let p = pcm.position(s, c.channel()).await.map_err(kind)?;
    assert_eq!((p.advanced, p.available), (112, 112));
    graph.stop(s, c).await.map_err(kind)?;
    graph.close(s, c).await.map_err(kind)?;
    pcm.close(s, c, &graph).await.map_err(kind)
}
fn stack(which: Plan) -> u64 {
    fixture::sweep(&async |s, plan| {
        fixture::exercise(s, plan, gpr::AUDIO_CHANNEL, async |link| {
            let mut dsp = Adsp::default();
            s.with_device(|m, _| {
                m.peer.respond_with_bus(move |cx, _, packet| {
                    let reply = dsp.exchange(cx, packet)?;
                    let opcode = gpr::Packet::parse(packet).unwrap().header.opcode;
                    if which == Plan::Ring && opcode == audioreach::apm::APM_CMD_GRAPH_START {
                        dsp.advance(cx, PULL, 112, 50);
                    }
                    if opcode == audioreach::apm::APM_CMD_SHARED_MEM_UNMAP_REGIONS {
                        assert_eq!(dsp.output, [0x73; 112]);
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
                Plan::Periods => periods(s, &mut c).await?,
                Plan::Ring => ring(s, &mut c).await?,
            }
            audio.stop(s).map_err(kind)?;
            router.stop(s).map_err(kind)
        })
        .await
    })
}
#[test]
fn periods_audit_and_removal() {
    let n = stack(Plan::Periods);
    println!("periods {n} accesses");
    assert!(n > 60);
}
#[test]
fn ring_audit_and_removal() {
    let n = stack(Plan::Ring);
    println!("ring {n} accesses");
    assert!(n > 60);
}
#[test]
fn period_dma_order() {
    let s = common::sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    for direction in [Direction::Playback, Direction::Capture] {
        let playback = direction == Direction::Playback;
        let (one, two);
        let instance = if playback { WRITE } else { common::READ };
        let mut pcm =
            Stream::<_, 2>::new(s.alloc(4096, 4096), instance, direction, 128, 4).unwrap();
        s.run(pcm.open(&s, &mut c)).unwrap();
        if playback {
            let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
            s.run(graph.open(&s, &mut c)).unwrap();
            s.run(graph.prepare(&s, &mut c)).unwrap();
            s.run(graph.start(&s, &mut c)).unwrap();
            s.clear_trace();
            one = pcm
                .try_write(&s, &mut c, &graph, &[7; 128], Mark::default())
                .unwrap();
        } else {
            let mut graph = Graph::<1>::new(common::CAPTURE).unwrap();
            s.run(graph.open(&s, &mut c)).unwrap();
            s.run(graph.prepare(&s, &mut c)).unwrap();
            s.run(graph.start(&s, &mut c)).unwrap();
            s.clear_trace();
            one = pcm.try_read(&s, &mut c, &graph).unwrap();
        }
        let notice = c.receive(&s).unwrap().unwrap();
        two = pcm.complete(&s, c.channel(), notice).unwrap().unwrap();
        assert_eq!(one, Some(two.tag));
        if !playback {
            pcm.copy(two.tag, 0, &mut [0; 128]).unwrap();
        }
        let trace: Vec<_> = s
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
            .collect();
        let to_device = [Ok(DmaOp::SyncForDevice), Err(Fence::DmaWrite)];
        if playback {
            assert_eq!(trace[0], Ok(DmaOp::Write));
            assert_eq!(trace[1..], to_device);
        } else {
            assert_eq!(trace[..2], to_device);
            assert_eq!(
                trace[2..],
                [Err(Fence::DmaRead), Ok(DmaOp::SyncForCpu), Ok(DmaOp::Read)]
            );
        }
    }
}
#[test]
fn a_direct_link_reports_every_removal() {
    let run = |at: Option<usize>| {
        let s = common::sim();
        if let Some(n) = at {
            s.with_device(|m, _| m.peer.vanish_at(n));
        }
        let mut mem = Memory::default();
        let mut c = mem.attach(config());
        let result = s.run(async {
            let mut port = Port(&s);
            let mut c = c.bind(&mut port);
            c.start(&s).await?;
            let mut votes = Votes::<1>::new();
            votes.acquire(&s, &mut c, Resource::Awake).await?;
            let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
            graph.open(&s, &mut c).await?;
            graph.close(&s, &mut c).await?;
            votes.release(&s, &mut c, Resource::Awake).await
        });
        assert_eq!(result.is_err(), c.state() == q6apm::State::Failed);
        (s.with_device(|m, _| m.peer.accesses), result)
    };
    let (n, ok) = run(None);
    ok.unwrap();
    for at in 1..=n {
        assert_eq!(run(Some(at)), (at, Err(q6apm::Error::Gone)));
    }
}
