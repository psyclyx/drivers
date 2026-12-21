//! Packet removal and ordering at DMA publication and completion.
mod common;
use common::{LAB, NEXT, OPEN, Pool, S, SOUND, cfg, host, model, sink};
use hw::{Fence, Kind, time::ms};
use probe::{DmaOp, Record};
use q6::lsm::Media;
use q6listen::{Command, Error, Input, Lab, Read, State};
use q6listen_model::{Model, Port};
fn direct(remove: Option<usize>) -> (usize, Result<(), Kind>) {
    let s = host();
    if let Some(n) = remove {
        s.with_device(|m, _| m.link.vanish_at(n));
    }
    let mut pool = Pool::new(&s);
    let mut c = pool.start(&s, cfg());
    let result = s
        .run_within(ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port, sink);
            client.execute(&s, S, OPEN).await?;
            let input = Input {
                port: 0x1001,
                unprocessed: true,
                media: Some(Media::standard(16_000, 16, 2).unwrap()),
                variable: true,
            };
            client.connect(&s, S, input).await?;
            client.load(&s, S, SOUND, model(0, 33), &[77; 137]).await?;
            client
                .lookahead(
                    &s,
                    S,
                    Lab {
                        channels: &[255, 0],
                        ..Lab::LINUX
                    },
                )
                .await?;
            client.execute(&s, S, Command::Map(LAB)).await?;
            client.execute(&s, S, Command::Start).await?;
            s.with_device(|m, _| m.detect(S, 1, &[35]));
            client.step(&s)?;
            let ticket = client.try_read(&s, S, NEXT)?.unwrap();
            assert!(matches!(client.wait_read(&s, ticket).await?, Read::Data(_)));
            let mut dst = [0; 640];
            client.controller().copy(ticket, &mut dst)?;
            assert_eq!(dst, [0x33; 640]);
            client.release(ticket)?;
            client.shutdown(&s, S).await?;
            c.stop(&s)
        })
        .unwrap();
    let accesses = s.with_device(|m, _| m.link.accesses);
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| *m = Model::default());
        c.after_reset(&s);
    }
    for index in [SOUND, LAB] {
        assert!(c.local(index).is_ok());
    }
    (accesses, result.map_err(|e: Error| e.kind()))
}
#[test]
fn removal_during_every_packet_transition() {
    let (count, result) = direct(None);
    result.unwrap();
    println!("LSM direct {count}");
    assert!(count >= 36);
    for n in 1..=count {
        assert_eq!(direct(Some(n)), (n, Err(Kind::Gone)));
    }
}
#[test]
fn model_dma_and_capture_ranges_are_synchronized_in_order() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let trace = || {
        s.records()
            .into_iter()
            .filter_map(|r| match r.record {
                Record::Dma(d) => Some(Ok((d.op, d.offset, d.len))),
                Record::Fence(f) => Some(Err(f)),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    s.clear_trace();
    s.run(client.load(&s, S, SOUND, model(0, 2), &[5; 79]))
        .unwrap();
    assert_eq!(
        trace(),
        [
            Ok((DmaOp::Write, 0, 16)),
            Ok((DmaOp::Write, 16, 79)),
            Ok((DmaOp::SyncForDevice, 0, 8192)),
            Err(Fence::DmaWrite),
            Err(Fence::DmaWrite)
        ]
    );
    s.clear_trace();
    let ticket = client.try_read(&s, S, NEXT).unwrap().unwrap();
    assert_eq!(
        trace(),
        [Ok((DmaOp::SyncForDevice, 640, 640)), Err(Fence::DmaWrite)]
    );
    s.clear_trace();
    s.run(client.wait_read(&s, ticket)).unwrap();
    client.controller().copy(ticket, &mut [0; 640]).unwrap();
    assert_eq!(
        trace(),
        [
            Err(Fence::DmaRead),
            Ok((DmaOp::SyncForCpu, 640, 640)),
            Ok((DmaOp::Read, 640, 640))
        ]
    );
    s.run(client.shutdown(&s, S)).unwrap();
}

#[test]
fn dma_capture_over_glink_and_the_apr_router() {
    use q6::lsm::opcode;
    use q6listen::{Controller, Role, Slot, Window};
    use qcom_apr::{Controller as Router, Endpoint, Remote, Route};
    use qcom_glink_model::fixture::{self, kind};
    let count = fixture::sweep(&async |s, plan| {
        let routes = [Route::service(apr::service::LSM)];
        let mut endpoints = [Endpoint::new(&routes, &mut [])];
        let mut staging = [0; 512];
        let mut router = Router::new(Remote::Audio, &mut endpoints, &mut staging).map_err(kind)?;
        let mut scratch = [0; 256];
        let mut slots = [Slot::new(); 2];
        let mut windows = [Role::Sound, Role::LookAhead]
            .map(|role| Window::new(s.alloc(4096, 4096), role).unwrap());
        let mut c = Controller::new(cfg(), &mut windows, &mut slots, &mut scratch).map_err(kind)?;

        let mut previous: Option<(q6listen::Ticket, q6listen::Ticket, q6::memory::Handle)> = None;
        fixture::restart(s, plan, apr::AUDIO_CHANNEL, async |fresh, link| {
            if let Some((ready, pending, _)) = previous {
                assert!(fresh);
                // A stale response and full read loan survived in the old
                // FIFO and DMA buffer. Neither authorizes CPU access.
                assert!(matches!(
                    router.port(s, link, 0),
                    Err(qcom_apr::Error::Gone)
                ));
                router.start(s).map_err(kind)?;
                let mut p = router.port(s, link, 0).map_err(kind)?;
                assert!(matches!(
                    c.bind(&mut p, sink).step(s),
                    Err(q6listen::Error::Gone)
                ));
                assert!(c.stream(S).buffering);
                assert!(matches!(c.read(ready), Ok(Read::Data(_))));
                assert_eq!(c.read(pending), Ok(Read::Pending));
                assert!(c.copy(ready, &mut [0; 640]).is_err());
                assert!(c.release(ready).is_err());
                assert!(c.local(1).is_err());
                assert!(c.start(s).is_err());
                c.after_reset(s);
                assert!(!c.stream(S).open());
                assert!(c.read(pending).is_err());
                assert!(c.read(ready).is_err());
                assert_eq!(c.window(1).unwrap().handle(), None);
            }
            if !fresh {
                router.start(s).map_err(kind)?;
            }
            let sample = if fresh { 0x88 } else { 0x33 };

            let mut peer = Model::default();
            let (notify, events) = std::sync::mpsc::channel();
            s.with_device(|m, _| {
                m.peer.respond_with_bus(move |cx, _, bytes| {
                    let response = peer.exchange(cx, bytes)?;
                    if apr::Packet::parse(bytes).unwrap().header.opcode == opcode::START {
                        peer.audio(
                            S,
                            q6listen_model::Audio {
                                bytes: vec![sample; 640],
                                ..Default::default()
                            },
                        );
                        peer.detect(S, 120, &[85]);
                        notify.send(peer.link.pop().unwrap()).unwrap();
                    }
                    Some(response)
                });
            });
            c.start(s).map_err(kind)?;
            let mut port = router.port(s, link, 0).map_err(kind)?;
            let mut client = c.bind(&mut port, sink);
            client.execute(s, S, OPEN).await.map_err(kind)?;
            client
                .load(s, S, 0, model(0, 7), &[36; 119])
                .await
                .map_err(kind)?;
            client.lookahead(s, S, Lab::LINUX).await.map_err(kind)?;
            client.execute(s, S, Command::Map(1)).await.map_err(kind)?;
            client.execute(s, S, Command::Start).await.map_err(kind)?;
            fixture::post(s, &events.try_recv().unwrap());
            client
                .execute(s, S, Command::Get(common::PARAM, 120))
                .await
                .map_err(kind)?;
            assert!(client.controller().stream(S).buffering);
            let block = q6listen::Block::prefix(1, 640);
            let ticket = client.try_read(s, S, block).map_err(kind)?.unwrap();
            client.wait_read(s, ticket).await.map_err(kind)?;
            let mut audio = [0; 640];
            client.controller().copy(ticket, &mut audio).map_err(kind)?;
            assert_eq!(audio, [sample; 640]);
            let handle = client.controller().window(1).unwrap().handle().unwrap();
            if let Some((ready, pending, prior)) = previous {
                assert_eq!(prior, handle);
                assert_eq!(ready.index(), ticket.index());
                assert_ne!(ready, ticket);
                assert!(client.controller().read(pending).is_err());
                assert!(client.controller().read(ready).is_err());
            } else {
                let another = q6listen::Block {
                    offset: 640,
                    ..block
                };
                let pending = client
                    .try_read(s, S, another)
                    .map_err(kind)?
                    .ok_or(Kind::Device)?;
                previous = Some((ticket, pending, handle));
                return Ok(());
            }
            client.shutdown(s, S).await.map_err(kind)?;
            c.stop(s).map_err(kind)?;
            router.stop(s).map_err(kind)
        })
        .await
    });
    println!("LSM GLINK {count}");
    assert!(count > 140);
}

#[test]
fn translated_model_and_lookahead_survive_a_cancelled_capture_wait() {
    use hw::time::us;
    use iommu::Prot;
    use q6::lsm::opcode;
    use q6listen::{Block, Controller, Role, Slot, Window};
    use q6listen_model::Fault;
    use qcom_dsp_dma_model::v500::{Transfer, assert_reclaimed, audio};
    use sim::DmaAccess::{Read as Load, Write as Store};

    let s = host();
    let traffic = audio(&s, [Prot::READ, Prot::RW], |[image, pcm]| {
        let order = [pcm.original(), image.original()];
        let mut windows = [
            Window::new(image, Role::Sound).unwrap(),
            Window::new(pcm, Role::LookAhead).unwrap(),
        ];
        let mut slots = [Slot::new(); 1];
        let mut scratch = [0; 512];
        let mut c = Controller::new(cfg(), &mut windows, &mut slots, &mut scratch).unwrap();
        c.start(&s).unwrap();
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        s.run(async {
            client.execute(&s, S, OPEN).await.unwrap();
            client
                .load(&s, S, 0, model(0, 7), &[0x2c; 4096])
                .await
                .unwrap();
            client.lookahead(&s, S, Lab::LINUX).await.unwrap();
            client.execute(&s, S, Command::Map(1)).await.unwrap();
            client.execute(&s, S, Command::Start).await.unwrap();
        });
        s.with_device(|m, _| {
            m.detect(S, 88, &[1]);
            m.inject(opcode::READ, Fault::Hold);
        });
        client.step(&s).unwrap();
        let block = Block {
            index: 1,
            offset: 4032,
            bytes: 640,
        };
        let ticket = client.try_read(&s, S, block).unwrap().unwrap();
        s.clear_trace();
        assert!(s.run_within(us(60), client.wait_read(&s, ticket)).is_none());
        assert_eq!(client.controller().read(ticket), Ok(Read::Pending));
        assert!(client.controller().copy(ticket, &mut [0; 640]).is_err());
        assert!(client.validate(S, Command::Unmap(1)).is_err());
        assert!(client.release(ticket).is_err());
        assert!(
            !s.records()
                .iter()
                .any(|r| matches!(r.record, Record::Dma(_)))
        );
        s.with_device(|m, _| m.link.release(0));
        assert!(matches!(
            s.run(client.wait_read(&s, ticket)),
            Ok(Read::Data(_))
        ));
        let mut data = [0; 640];
        assert_eq!(client.controller().copy(ticket, &mut data), Ok(640));
        assert_eq!(data, [0x33; 640]);
        client.release(ticket).unwrap();
        s.clear_trace();
        s.run(client.shutdown(&s, S)).unwrap();
        c.stop(&s).unwrap();
        assert!(windows.into_iter().all(|w| w.into_buffer().is_ok()));
        assert_reclaimed(&s, &order);
    });
    assert_eq!(
        traffic,
        [
            Transfer {
                slot: 0,
                access: Load,
                offset: 0,
                bytes: 4096
            },
            Transfer {
                slot: 0,
                access: Load,
                offset: 4096,
                bytes: 16
            },
            Transfer {
                slot: 1,
                access: Store,
                offset: 4032,
                bytes: 64
            },
            Transfer {
                slot: 1,
                access: Store,
                offset: 4096,
                bytes: 576
            },
        ]
    );
}

#[test]
fn stale_port_cannot_overwrite_a_staged_model() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.open(&s);
    c.prepare(S, SOUND, model(0, 7), &[0xac; 29]).unwrap();
    let mut port = ipc_model::Boot::new(Port(&s), 1);
    s.clear_trace();
    assert_eq!(
        s.run(
            c.bind(&mut port, sink)
                .load(&s, S, SOUND, model(0, 9), &[0x34; 31])
        ),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Dma(_)))
    );
    s.with_device(|m, _| *m = Model::default());
    c.after_reset(&s);
    let data = c.local(SOUND).unwrap();
    let mut bytes = [0; 29];
    hw::DmaBuffer::read_bytes(data, 16, &mut bytes);
    assert_eq!(bytes, [0xac; 29]);
}

#[test]
fn stale_shutdown_preserves_confirmed_capture_until_reset() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let ticket = client.try_read(&s, S, NEXT).unwrap().unwrap();
    let completion = s.run(client.wait_read(&s, ticket)).unwrap();
    s.run(client.execute(&s, S, Command::EndBuffer)).unwrap();
    s.run(client.execute(&s, S, Command::Stop)).unwrap();
    let mut fresh = ipc_model::Boot::new(Port(&s), 1);
    assert_eq!(
        s.run(c.bind(&mut fresh, sink).shutdown(&s, S)),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.read(ticket), Ok(completion));
    assert!(c.local(LAB).is_err());
    s.with_device(|m, _| *m = Model::default());
    c.after_reset(&s);
    assert!(c.read(ticket).is_err());
}
