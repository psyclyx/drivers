//! Readiness, graph lifecycle and tagged periods.
mod common;
use audioreach::{apm, data, data::Flags, module, param::key};
use common::{CAPTURE, Memory, PLAYBACK, READ, SINK, WRITE, config, settings, sim};
use hw::time::us;
use proptest::prelude::*;
use q6apm::{
    Direction, Error, Fault, Graph, GraphState, Invalid, Mark, Payload, State, Stream, Wait,
};
use q6apm_model::{FAILED, Fault as Inject, Model, ModelConfig, Phase, Port};
use sim::{DMA_BASE, Sim};
const STATE: Error = Error::Invalid(Invalid::State);
#[test]
fn start_waits_for_the_framework() {
    let s = Sim::new(
        Model::new(ModelConfig {
            starting: 3,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    // One query is lost and one is rejected while the DSP boots.
    s.with_device(|m, _| m.peer.inject(apm::APM_CMD_GET_SPF_STATE, Inject::Missing));
    s.run(c.bind(&mut Port(&s)).start(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, _| assert_eq!(m.peer.requests.len(), 4));
    c.stop(&s).unwrap();
    s.with_device(|m, _| m.peer.inject(apm::APM_CMD_GET_SPF_STATE, Inject::Reject(9)));
    s.run(c.bind(&mut Port(&s)).start(&s)).unwrap();

    let dead = Sim::new(
        Model::new(ModelConfig {
            starting: usize::MAX,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let e = dead.run(c.bind(&mut Port(&dead)).start(&dead)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        }
    ));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn playback_runs_and_drains() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 2>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 256, 4).unwrap();
    s.run(graph.open(&s, &mut c)).unwrap();
    s.run(pcm.open(&s, &mut c)).unwrap();
    assert_eq!(c.channel().owned(), 2);
    s.run(graph.set(&s, &mut c, &settings())).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.parameter(SINK, key::I2S_INTF_CFG).unwrap(),
            [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0]
        );
        assert!(m.parameter(WRITE, key::MEDIA_FORMAT).is_some());
    });
    // No data before the prepare, and none after the stop.
    let quiet = Mark::default();
    assert_eq!(
        pcm.try_write(&s, &mut c, &graph, &[1; 256], quiet),
        Err(STATE)
    );
    s.run(graph.prepare(&s, &mut c)).unwrap();
    let first = pcm
        .try_write(&s, &mut c, &graph, &[1; 256], quiet)
        .unwrap()
        .unwrap();
    assert_eq!(c.receive(&s), Ok(None));
    s.run(graph.start(&s, &mut c)).unwrap();
    let last = Mark {
        timestamp: Some(77),
        flags: Flags::LAST,
    };
    let second = pcm
        .try_write(&s, &mut c, &graph, &[2; 128], last)
        .unwrap()
        .unwrap();
    assert_eq!(
        pcm.try_write(&s, &mut c, &graph, &[3; 128], quiet),
        Ok(None)
    );
    s.run(graph.drain(&s, &mut c, WRITE)).unwrap();
    for (tag, n) in [(first, 256), (second, 128)] {
        let notice = c.pop().unwrap();
        let done = pcm.complete(&s, c.channel(), notice).unwrap().unwrap();
        assert_eq!((done.tag, done.status, done.bytes), (tag, 0, n));
        assert_eq!(pcm.complete(&s, c.channel(), notice), Ok(None));
    }
    s.with_device(|m, _| {
        assert_eq!(m.output, [[1; 256].as_slice(), &[2; 128]].concat());
        assert_eq!(m.marks, [(0, 0), (77, 0xc000_0000)]);
    });
    assert_eq!(s.run(graph.close(&s, &mut c)), Err(STATE));
    s.run(graph.stop(&s, &mut c)).unwrap();
    s.run(graph.close(&s, &mut c)).unwrap();
    s.run(pcm.close(&s, &mut c, &graph)).unwrap();
    assert!(pcm.into_buffer().is_ok());
    c.checked(&s).unwrap();
    s.with_device(|m, _| assert!(m.maps.is_empty() && m.graphs.is_empty()));
}
#[test]
fn capture_copies_only_valid_bytes() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<1>::new(CAPTURE).unwrap();
    let mut pcm =
        Stream::<_, 3>::new(s.alloc(4096, 4096), READ, Direction::Capture, 96, 4).unwrap();
    s.run(async {
        graph.open(&s, &mut c).await?;
        pcm.open(&s, &mut c).await?;
        graph.prepare(&s, &mut c).await?;
        graph.start(&s, &mut c).await
    })
    .unwrap();
    s.with_device(|m, _| m.input.extend(0..192));
    for round in 0..2u8 {
        let tag = pcm.try_read(&s, &mut c, &graph).unwrap().unwrap();
        let notice = c.receive(&s).unwrap().unwrap();
        let done = pcm.complete(&s, c.channel(), notice).unwrap().unwrap();
        assert_eq!((done.tag, done.bytes), (tag, 96));
        assert!(done.capture.unwrap().flags.contains(Flags::TIMESTAMP));
        let mut b = [0; 200];
        assert_eq!(pcm.copy(tag, 90, &mut b), Ok(6));
        assert_eq!(
            b[..6],
            core::array::from_fn::<_, 6, _>(|i| round * 96 + 90 + i as u8)
        );
        assert_eq!(
            pcm.copy(tag, 97, &mut b),
            Err(Error::Invalid(Invalid::Range))
        );
        assert_eq!(pcm.occupied(), 1);
        pcm.release(tag).unwrap();
        assert!(pcm.release(tag).is_err());
    }
    // A rejected or failed read returns the slot without data.
    s.with_device(|m, _| {
        m.peer.inject(
            data::DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2,
            Inject::Reject(5),
        );
    });
    let tag = pcm.try_read(&s, &mut c, &graph).unwrap().unwrap();
    let notice = c.receive(&s).unwrap().unwrap();
    assert_eq!(
        notice.payload,
        Payload::Rejected(data::DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2, 5)
    );
    let done = pcm.complete(&s, c.channel(), notice).unwrap().unwrap();
    assert_eq!((done.tag, done.status, done.capture), (tag, 5, None));
    assert_eq!(pcm.occupied(), 0);
}
#[test]
fn an_impossible_completion_keeps_the_period() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<1>::new(CAPTURE).unwrap();
    let mut pcm =
        Stream::<_, 1>::new(s.alloc(4096, 4096), READ, Direction::Capture, 96, 4).unwrap();
    s.run(async {
        graph.open(&s, &mut c).await?;
        pcm.open(&s, &mut c).await?;
        graph.prepare(&s, &mut c).await?;
        graph.start(&s, &mut c).await
    })
    .unwrap();
    pcm.try_read(&s, &mut c, &graph).unwrap().unwrap();
    let good = c.receive(&s).unwrap().unwrap();
    let Payload::Data(data::Notice::Read {
        address,
        map,
        status,
        data: got,
    }) = good.payload
    else {
        panic!()
    };
    let with = |address, map, got| q6apm::Notice {
        payload: Payload::Data(data::Notice::Read {
            address,
            map,
            status,
            data: got,
        }),
        ..good
    };
    let big = data::Captured {
        offset: 8,
        bytes: 92,
        ..got
    };
    let odd = data::Captured { bytes: 6, ..got };
    let wrap = data::Captured {
        offset: u32::MAX,
        ..got
    };
    for bad in [
        with(address + 64, map, got),
        with(address, map + 1, got),
        with(address, map, big),
        with(address, map, odd),
        with(address, map, wrap),
    ] {
        assert_eq!(
            pcm.complete(&s, c.channel(), bad),
            Err(Error::Device(Fault::Mismatch))
        );
        assert_eq!(pcm.occupied(), 1);
    }
    let mut other = good;
    other.header.source.port = 1;
    assert_eq!(pcm.complete(&s, c.channel(), other), Ok(None));
    assert!(pcm.complete(&s, c.channel(), good).unwrap().is_some());
}
#[test]
fn flush_reclaims_and_ignores_late_answers() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 1>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 64, 4).unwrap();
    s.run(async {
        graph.open(&s, &mut c).await?;
        pcm.open(&s, &mut c).await?;
        graph.prepare(&s, &mut c).await
    })
    .unwrap();
    let mark = Mark::default();
    let old = pcm
        .try_write(&s, &mut c, &graph, &[1; 64], mark)
        .unwrap()
        .unwrap();
    // The DSP still owns the period.
    assert_eq!(
        s.run(pcm.close(&s, &mut c, &graph)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(pcm.flush(&s, &mut c, &mut graph)).unwrap();
    assert_eq!((pcm.occupied(), graph.state()), (0, GraphState::Prepared));
    let new = pcm
        .try_write(&s, &mut c, &graph, &[2; 64], mark)
        .unwrap()
        .unwrap();
    assert_eq!((old.slot, new.slot), (0, 0));
    let late = c.receive(&s).unwrap().unwrap();
    assert_eq!(late.header.token, old.token);
    assert_eq!(pcm.complete(&s, c.channel(), late), Ok(None));
    assert_eq!(pcm.occupied(), 1);
    // A close of the graph returns the queued period as well.
    s.run(graph.close(&s, &mut c)).unwrap();
    s.run(pcm.close(&s, &mut c, &graph)).unwrap();
    s.with_device(|m, _| assert!(m.output.is_empty() && m.maps.is_empty()));
}
#[test]
fn a_rejection_changes_no_ownership() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 1>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 64, 4).unwrap();
    let reject = |op| s.with_device(|m, _| m.peer.inject(op, Inject::Reject(FAILED)));
    let failed = Err(Error::Device(Fault::Status(FAILED)));
    reject(apm::APM_CMD_GRAPH_OPEN);
    assert_eq!(s.run(graph.open(&s, &mut c)), failed);
    assert!(!graph.active());
    s.run(graph.open(&s, &mut c)).unwrap();
    reject(apm::APM_CMD_SHARED_MEM_MAP_REGIONS);
    assert_eq!(s.run(pcm.open(&s, &mut c)), failed);
    assert_eq!(pcm.handle(), None);
    s.run(pcm.open(&s, &mut c)).unwrap();
    for (op, state) in [
        (apm::APM_CMD_GRAPH_PREPARE, GraphState::Open),
        (apm::APM_CMD_GRAPH_START, GraphState::Prepared),
        (apm::APM_CMD_GRAPH_STOP, GraphState::Started),
    ] {
        reject(op);
        for expected in [failed, Ok(())] {
            assert_eq!(graph.state(), state);
            let got = s.run(async {
                match op {
                    apm::APM_CMD_GRAPH_PREPARE => graph.prepare(&s, &mut c).await,
                    apm::APM_CMD_GRAPH_START => graph.start(&s, &mut c).await,
                    _ => graph.stop(&s, &mut c).await,
                }
            });
            assert_eq!(got, expected);
        }
    }
    reject(apm::APM_CMD_GRAPH_CLOSE);
    assert_eq!(s.run(graph.close(&s, &mut c)), failed);
    assert!(graph.active());
    s.run(graph.close(&s, &mut c)).unwrap();
    reject(apm::APM_CMD_SHARED_MEM_UNMAP_REGIONS);
    assert_eq!(s.run(pcm.close(&s, &mut c, &graph)), failed);
    assert!(pcm.handle().is_some());
    s.run(pcm.close(&s, &mut c, &graph)).unwrap();
    assert_eq!(c.channel().owned(), 0);
}
#[test]
fn a_lost_reply_needs_a_reset() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 1>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 64, 4).unwrap();
    {
        let mut port = Port(&s);
        let mut c = c.bind(&mut port);
        s.run(graph.open(&s, &mut c)).unwrap();
        s.with_device(|m, _| {
            m.peer
                .inject(apm::APM_CMD_SHARED_MEM_MAP_REGIONS, Inject::Missing);
        });
        assert!(matches!(
            s.run(pcm.open(&s, &mut c)),
            Err(Error::Timeout { .. })
        ));
    }
    assert_eq!(c.state(), State::Failed);
    let opcode = c.interrupted().unwrap().header.opcode;
    assert_eq!(opcode, apm::APM_CMD_SHARED_MEM_MAP_REGIONS);
    // The DSP may have the address, so the buffer stays pinned.
    let Err(mut pcm) = pcm.into_buffer() else {
        panic!()
    };
    assert!(pcm.recover(&s, &c).is_err() && graph.recover(&s, &c).is_err());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    pcm.recover(&s, &c).unwrap();
    graph.recover(&s, &c).unwrap();
    assert_eq!(graph.state(), GraphState::Idle);
    assert!(pcm.into_buffer().is_ok());
    s.run(c.bind(&mut Port(&s)).start(&s)).unwrap();
}
#[test]
fn cancellation_fails_a_published_command_only() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    s.with_device(|m, _| m.peer.busy = usize::MAX);
    {
        let mut c = c.bind(&mut port);
        assert!(s.run_within(us(60), graph.open(&s, &mut c)).is_none());
    }
    // Nothing reached the DSP.
    assert_eq!(c.state(), State::Running);
    graph.recover(&s, &c).unwrap();
    s.with_device(|m, _| {
        m.peer.busy = 0;
        m.peer.delay = usize::MAX;
    });
    {
        let mut c = c.bind(&mut port);
        assert!(s.run_within(us(60), graph.open(&s, &mut c)).is_none());
    }
    assert_eq!(c.state(), State::Failed);
    assert!(graph.active() && graph.recover(&s, &c).is_err());
}
#[test]
fn close_all_spares_the_graphs_of_this_kernel() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    // A graph of another client on the same DSP.
    s.with_device(|m, _| m.graphs.insert(9, Phase::Started));
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    s.run(graph.open(&s, &mut c)).unwrap();
    assert_eq!(s.run(c.close_all(&s)), Err(Error::Invalid(Invalid::Busy)));
    s.run(graph.close(&s, &mut c)).unwrap();
    s.run(c.close_all(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.graphs.len(), 0));
}
#[test]
fn stale_and_foreign_packets_are_skipped() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    s.with_device(|m, _| {
        m.peer.accepted = true;
        m.peer
            .inject(apm::APM_CMD_SHARED_MEM_MAP_REGIONS, Inject::Stale);
    });
    let mut map = q6apm::Mapping::new(s.alloc(4096, 4096), 0).unwrap();
    s.run(map.map(&s, &mut c)).unwrap();
    s.with_device(|m, _| {
        m.peer
            .inject(apm::APM_CMD_SHARED_MEM_UNMAP_REGIONS, Inject::Short);
    });
    // A malformed packet says nothing about the command.
    assert!(matches!(
        s.run(map.unmap(&s, &mut c)),
        Err(Error::Device(Fault::Envelope(_)))
    ));
    assert_eq!(c.channel().state(), State::Failed);
    assert!(map.into_buffer().is_err());
}
#[test]
fn a_zero_handle_is_not_accepted() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    s.with_device(|m, _| {
        m.peer
            .inject(apm::APM_CMD_SHARED_MEM_MAP_REGIONS, Inject::Zero);
    });
    let mut map = q6apm::Mapping::new(s.alloc(4096, 4096), 0).unwrap();
    assert!(matches!(
        s.run(map.map(&s, &mut c)),
        Err(Error::Device(Fault::Payload(_)))
    ));
    assert_eq!(c.channel().state(), State::Failed);
    assert!(map.assigned());
}
#[test]
fn invalid_requests_touch_nothing() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let before = s.with_device(|m, _| m.peer.accesses);
    assert!(matches!(
        Graph::<1>::new(PLAYBACK),
        Err(Error::Invalid(Invalid::Graph))
    ));
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    assert_eq!(s.run(graph.prepare(&s, &mut c)), Err(STATE));
    assert_eq!(s.run(graph.set(&s, &mut c, &settings())), Err(STATE));
    let new = |bytes, period, frame, instance| {
        Stream::<_, 2>::new(
            s.alloc(bytes, 4096),
            instance,
            Direction::Playback,
            period,
            frame,
        )
        .map(|_| ())
        .is_err()
    };
    assert!(new(4096, 0, 4, 1) && new(4096, 6, 4, 1) && new(4096, 64, 0, 1));
    assert!(new(4096, 2052, 4, 1) && new(1000, 64, 4, 1) && new(4096, 64, 4, 0));
    assert!(!new(4096, 2048, 4, 1));
    assert_eq!(s.with_device(|m, _| m.peer.accesses), before);
    s.run(graph.open(&s, &mut c)).unwrap();
    // Instances outside the graph are refused.
    let foreign = [audioreach::param::Setting::new(
        module::APM,
        audioreach::param::Parameter::Enable(true),
    )];
    assert_eq!(
        s.run(graph.set(&s, &mut c, &foreign)),
        Err(Error::Invalid(Invalid::Endpoint))
    );
    assert_eq!(s.run(graph.drain(&s, &mut c, WRITE)), Err(STATE));
}
proptest! {
    #[test]
    fn periods_keep_order_and_bytes(sizes in prop::collection::vec(1usize..=64, 1..30), depth in 1usize..=4) {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut c = c.bind(&mut port);
        let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
        let mut pcm = Stream::<_, 4>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 256, 4).unwrap();
        s.run(async {
            graph.open(&s, &mut c).await?;
            pcm.open(&s, &mut c).await?;
            graph.prepare(&s, &mut c).await?;
            graph.start(&s, &mut c).await
        }).unwrap();
        let mut sent = Vec::new();
        for (i, n) in sizes.into_iter().enumerate() {
            let period = vec![i as u8; n * 4];
            while pcm.occupied() as usize >= depth {
                let notice = c.receive(&s).unwrap().unwrap();
                pcm.complete(&s, c.channel(), notice).unwrap().unwrap();
            }
            pcm.try_write(&s, &mut c, &graph, &period, Mark::default()).unwrap().unwrap();
            sent.extend(period);
        }
        s.with_device(|m, _| assert_eq!(m.output, sent));
    }
}
#[test]
fn a_stored_graph_opens_from_shared_memory() {
    use audioreach::{
        param::{Parameter, Setting},
        remote::{Order, Parameters, Remote},
    };
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut area = q6apm::Mapping::new(s.alloc(4096, 4096), 0).unwrap();
    let words = |w: &[u32]| -> Vec<u8> { w.iter().flat_map(|w| w.to_le_bytes()).collect() };
    let mut out = [0; 256];
    let mut all = Parameters::new(&mut out);
    all.raw(1, 0x0800_1001, &words(&[1, 0x4001, 0])).unwrap();
    let modules = [1, 0x4001, 0x5001, 1, param_id(), WRITE];
    all.raw(1, 0x0800_1002, &words(&modules)).unwrap();
    let len = all.len();
    assert!(area.place(&s, c.channel(), 0, &out[..len]).is_err());
    s.run(area.map(&s, &mut c)).unwrap();
    let place = area.place(&s, c.channel(), 8, &out[..len]).unwrap();
    assert!(area.place(&s, c.channel(), 4040, &out[..len]).is_err());
    let mut graph = Graph::stored([0x4001], &[WRITE]).unwrap();
    assert!(graph.description().is_none());
    assert_eq!(
        s.run(graph.open(&s, &mut c)),
        Err(Error::Invalid(Invalid::Graph))
    );
    s.run(graph.open_stored(&s, &mut c, place)).unwrap();
    let mut all = Parameters::new(&mut out);
    let on = Setting::new(WRITE, Parameter::Enable(true));
    all.set(&on).unwrap();
    let len = all.len();
    let place = area.place(&s, c.channel(), 0, &out[..len]).unwrap();
    let order = Order::Set;
    s.run(c.command(&s, &Remote { order, place })).unwrap();
    s.with_device(|m, _| {
        let value = m.parameter(WRITE, key::MODULE_ENABLE).unwrap();
        assert_eq!(value, [1, 0, 0, 0]);
    });
    s.run(graph.prepare(&s, &mut c)).unwrap();
    s.run(graph.start(&s, &mut c)).unwrap();
    s.run(graph.stop(&s, &mut c)).unwrap();
    s.run(graph.close(&s, &mut c)).unwrap();
    s.run(area.unmap(&s, &mut c)).unwrap();
}
const fn param_id() -> u32 {
    audioreach::param::id::WR_SHARED_MEM_EP
}
