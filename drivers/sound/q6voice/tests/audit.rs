//! Packet removal, explicit DMA order and APR over GLINK + SMEM + IPCC.
mod common;
use common::{APP, GRAPH, PAGES, Pool, cfg, host, sink};
use hw::{Fence, Kind, time::ms};
use probe::{DmaOp, Record};
use q6::voice::{Control, Frame, Packet, id};
use q6voice::{Controller, Error, Options, State};
use q6voice_model::{Model, Port};
use qcom_apr::{Controller as Router, Endpoint, Remote};
use qcom_glink_model::fixture::{self, kind};
fn direct(remove: Option<usize>) -> (usize, Result<(), Kind>) {
    let s = host();
    if let Some(n) = remove {
        s.with_device(|m, _| m.link.vanish_at(n));
    }
    let mut pool = Pool::new(&s);
    let mut c = pool.attach();
    let result = s
        .run_within(ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port, sink);
            client.start(&s).await?;
            client.open(&s).await?;
            client.map(&s, PAGES).await?;
            client.shared(&s, PAGES).await?;
            client.graph(&s, GRAPH).await?;
            client.run(&s, Options::LINUX).await?;
            let pkt = Packet {
                timestamp: 1,
                frame: Frame {
                    media: id::AMR_WB,
                    bytes: &[1, 2],
                },
            };
            s.with_device(|m, cx| {
                m.encode(cx, APP, pkt);
                m.request(APP);
            });
            client.step(&s)?;
            assert_eq!(client.controller().read_encoded(&s, &mut [0; 8])?, pkt);
            assert!(client.consume(&s)?);
            client.step(&s)?;
            assert!(client.decode(&s, pkt)?);
            client.stop(&s).await
        })
        .unwrap();
    let accesses = s.with_device(|m, _| m.link.accesses);
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| *m = Model::default());
        c.after_reset(&s);
        assert!(c.local(PAGES).is_ok());
    }
    (accesses, result.map_err(|e: Error| e.kind()))
}
#[test]
fn surprise_removal_during_each_publication_and_receive() {
    let (n, result) = direct(None);
    result.unwrap();
    println!("CVD direct {n}");
    assert!(n > 40);
    for access in 1..=n {
        assert_eq!(direct(Some(access)), (access, Err(Kind::Gone)));
    }
}
#[test]
fn descriptor_is_released_only_after_a_matching_response() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.attach();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.start(&s)).unwrap();
    s.run(client.open(&s)).unwrap();
    let desc = client.controller().descriptor(PAGES).unwrap();
    s.clear_trace();
    assert!(
        client
            .try_submit(&s, q6::voice::Command::Map(desc))
            .unwrap()
    );
    let ops = || {
        s.records()
            .into_iter()
            .filter_map(|r| match r.record {
                Record::Dma(d) => Some(Ok((d.op, d.offset, d.len))),
                Record::Fence(f) => Some(Err(f)),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(
        ops(),
        [
            Ok((DmaOp::Write, 0, 24)),
            Ok((DmaOp::SyncForDevice, 0, 24)),
            Ok((DmaOp::SyncForDevice, 0, 8192)),
            Err(Fence::DmaWrite)
        ]
    );
    assert!(client.controller().window(PAGES).unwrap().assigned());
    assert!(
        client
            .controller()
            .window(PAGES)
            .unwrap()
            .handle()
            .is_none()
    );
    s.clear_trace();
    client.step(&s).unwrap();
    assert_eq!(ops(), [Err(Fence::DmaRead), Ok((DmaOp::SyncForCpu, 0, 24))]);
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn production_glink_router_voice_call() {
    let n = fixture::sweep(&async |s, plan| {
        fixture::exercise(s, plan, apr::AUDIO_CHANNEL, async |link| {
            let mut peer = Model::default();
            let mut bus = sim::Ctx::new(sim::DMA_BASE);
            s.with_device(|m, _| {
                m.peer
                    .respond_with(move |_, bytes| peer.exchange(&mut bus, bytes));
            });
            let routes = qcom_apr::voice(APP);
            let mut endpoints = [Endpoint::new(&routes, &mut [])];
            let mut rx = [0; 512];
            let mut router = Router::new(Remote::Audio, &mut endpoints, &mut rx).map_err(kind)?;
            router.start(s).map_err(kind)?;
            let mut scratch = [0; 256];
            let mut ctl =
                Controller::control_only(APP, Control::VOLTE, cfg(), &mut scratch).map_err(kind)?;
            let mut port = router.port(s, link, 0).map_err(kind)?;
            let mut client = ctl.bind(&mut port, sink);
            client.start(s).await.map_err(kind)?;
            client.open(s).await.map_err(kind)?;
            client.graph(s, GRAPH).await.map_err(kind)?;
            client.run(s, Options::LINUX).await.map_err(kind)?;
            assert!(client.controller().session().ready());
            client.stop(s).await.map_err(kind)?;
            router.stop(s).map_err(kind)
        })
        .await
    });
    println!("CVD GLINK {n}");
    assert!(n > 50);
}
