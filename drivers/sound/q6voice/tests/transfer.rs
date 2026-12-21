//! One-way vocoder and host PCM data paths through the model.
mod common;
use common::{APP, GRAPH, PCM, Pool, VOIP, cfg, host, sink};
use hw::{BusAddr, Fence};
use probe::{DmaOp, Record};
use q6::voice::{
    Access, Command, Direction, Event, Frame, Packet, Service, Tap, Transfer, id, opcode as op,
};
use q6voice::{
    Capture, Controller, Error, Fault, Invalid, Options, Play, Role, State, Step, Window,
};
use q6voice_model::Port;
const FRAME: Packet<'static> = Packet {
    timestamp: 17,
    frame: Frame {
        media: id::AMR_WB,
        bytes: &[1, 3, 5, 7, 9],
    },
};
const TX: Tap = Tap {
    path: Direction::Tx,
    transfer: Transfer::Both,
    rate: 16_000,
};
const RX: Tap = Tap {
    path: Direction::Rx,
    transfer: Transfer::Capture,
    rate: 8000,
};
const CAPTURE: Capture = Capture {
    offset: 128,
    capacity: 640,
};
const PLAY: Play<'static> = Play {
    offset: 1024,
    channels: 1,
    samples: &[0xac; 640],
};
#[test]
fn interleaved_inband_data_and_control_completion() {
    let s = host();
    let mut scratch = [0; 768];
    let mut c = Controller::control_only(APP, VOIP, cfg(), &mut scratch).unwrap();
    let mut received = Vec::new();
    s.run(async {
        let mut transport = Port(&s);
        let mut client = c.bind(&mut transport, |event: Event<'_>| {
            if let Event::Encoded(f) = event {
                received.extend_from_slice(f.bytes);
            }
        });
        client.start(&s).await.unwrap();
        client.open(&s).await.unwrap();
        client.graph(&s, GRAPH).await.unwrap();
        client.run(&s, Options::LINUX).await.unwrap();
        s.with_device(|m, cx| {
            m.encode(cx, APP, FRAME);
            m.request(APP);
        });
        assert!(client.try_submit(&s, Command::Dtmf(true)).unwrap());
        assert_eq!(client.step(&s), Ok(Step::Event));
        assert_eq!(client.step(&s), Ok(Step::Event));
        assert!(client.controller().requested());
        assert!(client.decode(&s, FRAME).unwrap());
        assert!(!client.controller().requested());
        assert!(client.controller().pending().is_some());
        client.finish(&s).await.unwrap();
        client.stop(&s).await.unwrap();
    });
    assert_eq!(received, FRAME.frame.bytes);
    s.with_device(|m, _| {
        assert_eq!(
            m.session(APP).decoded,
            [(0, id::AMR_WB, FRAME.frame.bytes.to_vec())]
        );
    });
}
#[test]
fn shared_vocoder_readback_backpressure_and_doorbells() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.with_device(|m, cx| {
        m.encode(cx, APP, FRAME);
        m.request(APP);
        m.link.busy = 1;
    });
    assert_eq!(client.step(&s), Ok(Step::Event));
    assert!(client.controller().encoded());
    assert_eq!(
        client.controller().read_encoded(&s, &mut [0; 4]),
        Err(Error::Invalid(Invalid::Space))
    );
    let mut out = [0; 32];
    s.clear_trace();
    assert_eq!(client.controller().read_encoded(&s, &mut out), Ok(FRAME));
    let records = s.records();
    assert!(matches!(records[0].record, Record::Fence(Fence::DmaRead)));
    assert!(
        matches!(records[1].record,Record::Dma(d) if d.op==DmaOp::SyncForCpu&&d.offset==4096&&d.len==4096)
    );
    assert!(!client.consume(&s).unwrap());
    assert!(client.controller().encoded());
    assert!(client.consume(&s).unwrap());
    assert!(!client.controller().encoded());
    assert_eq!(client.consume(&s), Err(Error::Invalid(Invalid::State)));
    assert_eq!(client.step(&s), Ok(Step::Event));
    s.with_device(|m, _| m.link.busy = 1);
    assert!(!client.decode(&s, FRAME).unwrap());
    assert!(client.controller().requested());
    s.clear_trace();
    assert!(client.decode(&s, FRAME).unwrap());
    let records = s.records();
    let n = records.len();
    assert!(
        matches!(records[n-2].record,Record::Dma(d) if d.op==DmaOp::SyncForDevice&&d.offset==0&&d.len==4096)
    );
    assert!(matches!(
        records[n - 1].record,
        Record::Fence(Fence::DmaWrite)
    ));
    s.run(client.stop(&s)).unwrap();
    s.with_device(|m, _| {
        let remote = m.session(APP);
        assert_eq!(remote.consumed, 1);
        assert_eq!(
            remote.decoded,
            [(17, id::AMR_WB, FRAME.frame.bytes.to_vec())]
        );
    });
}
#[test]
fn malformed_shared_payload_does_not_cross_page() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let addr = BusAddr(c.session().exchange.unwrap().encoder);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.with_device(|m, cx| {
        m.encode(cx, APP, FRAME);
        cx.write_u32_le(addr.offset(8), u32::MAX);
    });
    assert_eq!(client.step(&s), Ok(Step::Event));
    let mut out = [0xaa; 32];
    assert_eq!(
        client.controller().read_encoded(&s, &mut out),
        Err(Error::Device(Fault::Extent))
    );
    assert_eq!(out, [0xaa; 32]);
    assert!(client.consume(&s).unwrap());
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn concurrent_taps_pcm_injection_and_capture() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.run(&s, Options::LINUX).await.unwrap();
        client
            .execute(&s, Command::Pcm(handle, &[TX, RX]))
            .await
            .unwrap();
        assert_eq!(client.controller().host(), Some(handle));
        assert_eq!(
            client.pause_device(&s).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        assert!(client.push(&s, TX.path, Some(CAPTURE), Some(PLAY)).is_err());
        s.with_device(|m, _| {
            m.tick_pcm(APP, TX.path, TX.rate, 640);
            m.tick_pcm(APP, RX.path, RX.rate, 320);
        });
        assert_eq!(client.step(&s), Ok(Step::Event));
        assert_eq!(client.step(&s), Ok(Step::Event));
        assert_eq!(client.controller().tick(TX.path).unwrap().requested, 640);
        assert!(client.push(&s, TX.path, Some(CAPTURE), Some(PLAY)).unwrap());
        assert_eq!(
            client.push(&s, RX.path, Some(CAPTURE), None),
            Err(Error::Invalid(Invalid::Owned))
        );
        let rx = Capture {
            offset: 2048,
            capacity: 384,
        };
        assert!(client.push(&s, RX.path, Some(rx), None).unwrap());
        for _ in 0..2 {
            assert_eq!(client.step(&s), Ok(Step::Event));
        }
        assert_eq!(client.controller().captured(TX.path), Some(640));
        assert_eq!(client.controller().captured(RX.path), Some(320));
        assert_eq!(
            client.push(&s, TX.path, Some(CAPTURE), None),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(
            client.storage().read_pcm(&s, RX.path, &mut [0; 100]),
            Err(Error::Invalid(Invalid::Space))
        );
        let mut out = [0; 640];
        assert_eq!(client.storage().read_pcm(&s, RX.path, &mut out), Ok(320));
        assert_eq!(&out[..320], &[0xc3; 320]);
        assert_eq!(&out[320..], &[0; 320]);
        assert_eq!(client.storage().read_pcm(&s, TX.path, &mut out), Ok(640));
        assert_eq!(out, [0xc3; 640]);
        assert!(client.push(&s, TX.path, Some(CAPTURE), None).unwrap());
        client.stop(&s).await.unwrap();
    });
    s.with_device(|m, _| {
        assert_eq!(
            m.session(APP).injected,
            [(id::HOST_TX, PLAY.samples.to_vec())]
        );
    });
}
#[test]
fn reject_aliases_offsets_and_partial_frames_before_publication() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.run(client.execute(&s, Command::Pcm(handle, &[TX])))
        .unwrap();
    s.with_device(|m, _| m.tick_pcm(APP, TX.path, TX.rate, 640));
    client.step(&s).unwrap();
    let before = s.with_device(|m, _| m.link.accesses);
    for capture in [
        Capture {
            offset: 1,
            ..CAPTURE
        },
        Capture {
            capacity: 384,
            ..CAPTURE
        },
        Capture {
            offset: 8192,
            ..CAPTURE
        },
        Capture {
            offset: 1024,
            ..CAPTURE
        },
    ] {
        assert_eq!(
            client.push(&s, TX.path, Some(capture), Some(PLAY)),
            Err(Error::Invalid(Invalid::Memory))
        );
    }
    for play in [
        Play {
            samples: &[1],
            ..PLAY
        },
        Play {
            channels: 0,
            ..PLAY
        },
        Play {
            offset: u32::MAX,
            ..PLAY
        },
    ] {
        assert!(client.push(&s, TX.path, None, Some(play)).is_err());
    }
    assert_eq!(s.with_device(|m, _| m.link.accesses), before);
    s.with_device(|m, _| m.link.busy = 1);
    assert!(!client.push(&s, TX.path, Some(CAPTURE), Some(PLAY)).unwrap());
    assert!(client.push(&s, TX.path, Some(CAPTURE), Some(PLAY)).unwrap());
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn invalid_pcm_return_requires_recovery() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.run(client.execute(&s, Command::Pcm(handle, &[TX])))
        .unwrap();
    let mut bad = [0; 32];
    bad[..4].copy_from_slice(&id::HOST_TX.to_le_bytes());
    bad[4] = 1;
    s.with_device(|m, _| m.event(APP, Service::Processor, op::NOTIFY, &bad));
    assert_eq!(client.step(&s), Err(Error::Device(Fault::Event)));
    assert_eq!(c.state(), State::Failed);
    assert!(c.local(PCM).is_err());
    s.with_device(|m, _| *m = q6voice_model::Model::default());
    c.after_reset(&s);
    assert!(c.local(PCM).is_ok());
}

#[test]
fn terminating_command_blocks_further_publication() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.run(client.execute(&s, Command::Pcm(handle, &[TX])))
        .unwrap();
    s.with_device(|m, _| {
        m.tick_pcm(APP, TX.path, TX.rate, 640);
        m.request(APP);
    });
    client.step(&s).unwrap();
    client.step(&s).unwrap();
    assert!(client.try_submit(&s, Command::EndPcm).unwrap());
    assert_eq!(
        client.push(&s, TX.path, Some(CAPTURE), None),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(client.finish(&s)).unwrap();
    assert!(
        client
            .try_submit(&s, Command::State(q6::voice::State::Stopped))
            .unwrap()
    );
    assert_eq!(client.decode(&s, FRAME), Err(Error::Invalid(Invalid::Busy)));
    s.run(client.finish(&s)).unwrap();
    assert!(!client.controller().requested());
    s.run(client.stop(&s)).unwrap();
}

#[test]
fn stale_port_cannot_write_the_replacement_vocoder_page() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.with_device(|m, _| m.request(APP));
    assert_eq!(client.step(&s), Ok(Step::Event));
    assert!(client.checked(&s).unwrap().requested());
    let mut fresh = ipc_model::Boot::new(Port(&s), 0);
    s.clear_trace();
    assert_eq!(c.bind(&mut fresh, sink).decode(&s, FRAME), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Dma(_)))
    );
    c.after_reset(&s);
}
#[test]
fn grants_follow_the_dsp_direction_for_each_tap() {
    for access in [Access::Read, Access::Write] {
        let s = host();
        let mut pool = Pool::new(&s);
        pool.windows[PCM] = Window::with_access(s.alloc(8192, 4096), Role::Pcm, access).unwrap();
        let mut c = pool.setup(&s);
        let handle = c.window(PCM).unwrap().handle().unwrap();
        let play = Tap {
            transfer: Transfer::Playback,
            ..TX
        };
        let tap = if access == Access::Read { play } else { RX };
        s.run(async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port, sink);
            client.run(&s, Options::LINUX).await.unwrap();
            for taps in [
                &[TX][..],
                &[play, RX][..],
                &[if tap == play { RX } else { play }][..],
            ] {
                assert_eq!(
                    client.try_submit(&s, Command::Pcm(handle, taps)),
                    Err(Error::Invalid(Invalid::Mapping))
                );
                assert!(client.controller().host().is_none());
            }
            client
                .execute(&s, Command::Pcm(handle, &[tap]))
                .await
                .unwrap();
            s.with_device(|m, _| m.tick_pcm(APP, tap.path, tap.rate, tap.rate / 25));
            assert_eq!(client.step(&s), Ok(Step::Event));
            assert!(
                client
                    .push(&s, tap.path, Some(CAPTURE), Some(PLAY))
                    .is_err()
            );
            assert!(
                client
                    .push(
                        &s,
                        tap.path,
                        (tap == RX).then_some(CAPTURE),
                        (tap == play).then_some(PLAY)
                    )
                    .unwrap()
            );
            assert_eq!(client.step(&s), Ok(Step::Event));
            if tap == RX {
                let mut out = [0; 320];
                assert_eq!(client.storage().read_pcm(&s, RX.path, &mut out), Ok(320));
                assert_eq!(out, [0xc3; 320]);
            } else {
                s.with_device(|m, _| {
                    assert_eq!(
                        m.session(APP).injected,
                        [(id::HOST_TX, PLAY.samples.to_vec())]
                    );
                });
            }
            client.stop(&s).await.unwrap();
        });
    }
}

#[test]
fn malformed_playback_return_does_not_commit_paired_capture() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.setup(&s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(&s, Options::LINUX)).unwrap();
    s.run(client.execute(&s, Command::Pcm(handle, &[TX])))
        .unwrap();
    s.with_device(|m, _| m.tick_pcm(APP, TX.path, TX.rate, 640));
    assert_eq!(client.step(&s), Ok(Step::Event));
    assert!(client.push(&s, TX.path, Some(CAPTURE), Some(PLAY)).unwrap());
    s.with_device(|m, _| {
        let mut reply = m.link.pop().unwrap();
        // The captured extent is valid, but the input grant is unrelated.
        reply[apr::HEADER + 20] ^= 0x80;
        m.link.push(&reply);
    });
    s.clear_trace();
    assert_eq!(client.step(&s), Err(Error::Device(Fault::Event)));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.captured(TX.path), None);
    assert_eq!(c.tick(TX.path), None);
    assert!(c.local(PCM).is_err());
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Dma(_)))
    );
    s.with_device(|m, _| *m = q6voice_model::Model::default());
    c.after_reset(&s);
    assert!(c.local(PCM).is_ok());
}

#[test]
fn translated_vocoder_and_duplex_pcm_resume_after_cancelled_unmap() {
    use hw::time::us;
    use iommu::Prot;
    use q6voice_model::Fault as Inject;
    use qcom_dsp_dma_model::v500;
    use sim::DmaAccess::{Read, Write};

    let s = host();
    let transfers = v500::audio(
        &s,
        [Prot::READ, Prot::RW, Prot::RW],
        |[mut descriptor, exchange, pcm]| {
            let order = [exchange.original(), pcm.original()];
            let mut windows = [
                Window::new(exchange, Role::Exchange).unwrap(),
                Window::new(pcm, Role::Pcm).unwrap(),
            ];
            let mut scratch = [0; 768];
            let mut c = Controller::new(
                APP,
                VOIP,
                cfg(),
                &mut scratch,
                Some(&mut descriptor),
                &mut windows,
            )
            .unwrap();
            let mut port = Port(&s);
            let mut client = c.bind(&mut port, sink);
            s.run(async {
                client.start(&s).await.unwrap();
                client.open(&s).await.unwrap();
                client.map(&s, 0).await.unwrap();
                let handle = client.map(&s, 1).await.unwrap();
                client.shared(&s, 0).await.unwrap();
                client.graph(&s, GRAPH).await.unwrap();
                client.run(&s, Options::LINUX).await.unwrap();
                client
                    .execute(&s, Command::Pcm(handle, &[TX]))
                    .await
                    .unwrap();
            });
            s.with_device(|m, cx| {
                m.encode(cx, APP, FRAME);
                m.request(APP);
                m.tick_pcm(APP, TX.path, TX.rate, 640);
            });
            for _ in 0..3 {
                assert_eq!(client.step(&s), Ok(Step::Event));
            }
            assert_eq!(
                client.checked(&s).unwrap().read_encoded(&s, &mut [0; 32]),
                Ok(FRAME)
            );
            assert!(client.consume(&s).unwrap());
            assert!(client.decode(&s, FRAME).unwrap());
            let capture = Capture {
                offset: 3968,
                ..CAPTURE
            };
            assert!(client.push(&s, TX.path, Some(capture), Some(PLAY)).unwrap());
            assert_eq!(client.step(&s), Ok(Step::Event));
            let mut got = [0; 640];
            assert_eq!(
                client.checked(&s).unwrap().read_pcm(&s, TX.path, &mut got),
                Ok(640)
            );
            assert_eq!(got, [0xc3; 640]);
            s.with_device(|m, _| {
                assert_eq!(
                    m.session(APP).injected,
                    [(id::HOST_TX, PLAY.samples.to_vec())]
                );
                m.inject(op::UNMAP, Inject::Hold);
            });
            assert!(s.run_within(us(60), client.stop(&s)).is_none());
            assert_eq!(client.controller().pending().unwrap().opcode, op::UNMAP);
            assert!(client.storage().local(0).is_err());
            assert!(client.storage().local(1).is_err());
            s.with_device(|m, _| m.link.release(0));
            s.clear_trace();
            s.run(client.finish(&s)).unwrap();
            assert!(client.storage().local(0).is_ok());
            assert!(client.storage().local(1).is_err());
            s.run(client.stop(&s)).unwrap();
            assert!(windows.into_iter().all(|w| w.into_buffer().is_ok()));
            v500::assert_reclaimed(&s, &order);
        },
    );
    let spans = transfers
        .iter()
        .map(|p| (p.slot, p.access, p.offset, p.bytes))
        .collect::<Vec<_>>();
    assert_eq!(
        spans,
        [
            (0, Read, 0, 24),
            (0, Read, 0, 24),
            (1, Write, 4096, 17),
            (1, Read, 0, 4096),
            (2, Write, 3968, 128),
            (2, Write, 4096, 512),
            (2, Read, 1024, 640),
        ]
    );
}

const NARROW: Tap = Tap { rate: 8000, ..TX };

fn narrowband<'a>(
    s: &sim::Sim<q6voice_model::Model>,
    pool: &'a mut Pool,
) -> Controller<'a, common::Memory> {
    let mut c = pool.setup(s);
    let handle = c.window(PCM).unwrap().handle().unwrap();
    let mut port = Port(s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.run(s, Options::LINUX)).unwrap();
    s.run(client.execute(s, Command::Pcm(handle, &[NARROW])))
        .unwrap();
    s.with_device(|m, _| m.tick_pcm(APP, NARROW.path, NARROW.rate, 320));
    assert_eq!(client.step(s), Ok(Step::Event));
    c
}

#[test]
fn narrowband_injection_publishes_whole_dsp_blocks_only() {
    use hw::DmaBuffer;
    use probe::query;

    let s = host();
    let mut pool = Pool::new(&s);
    let data = pool.windows[PCM].local().unwrap();
    let base = data.bus_addr();
    data.write_bytes(3840, &[0x67; 640]);
    let mut c = narrowband(&s, &mut pool);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let tap = NARROW;

    // One 20 ms mono period starts in the last block of the first page.
    let play = Play {
        offset: 3968,
        samples: &[0xac; 320],
        channels: 1,
    };
    s.clear_trace();
    assert!(client.push(&s, tap.path, None, Some(play)).unwrap());
    let trace = s.records();
    let sync = |r: &Record, op| {
        r.dma()
            .is_some_and(|d| (d.base, d.op, d.offset, d.len) == (base, op, 3968, 384))
    };
    assert!(query::in_order(
        &trace,
        &[
            &|r| *r == Record::Fence(Fence::DmaRead),
            &|r| sync(r, DmaOp::SyncForCpu),
            &|r| sync(r, DmaOp::SyncForDevice),
            &|r| *r == Record::Fence(Fence::DmaWrite),
        ]
    ));
    assert_eq!(client.step(&s), Ok(Step::Event));

    // A zero-sample period still receives a grant return, without DMA.
    s.clear_trace();
    assert!(
        client
            .push(
                &s,
                tap.path,
                None,
                Some(Play {
                    samples: &[],
                    ..play
                })
            )
            .unwrap()
    );
    assert_eq!(query::count(&s.records(), |r| r.dma().is_some()), 0);
    assert_eq!(client.step(&s), Ok(Step::Event));
    s.run(client.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.session(APP).injected,
            [(id::HOST_TX, play.samples.to_vec()), (id::HOST_TX, vec![])]
        );
    });
    let data = pool.windows[PCM].local().unwrap();
    let mut bytes = [0; 640];
    data.read_bytes(3840, &mut bytes);
    assert_eq!(bytes[..128], [0x67; 128]);
    assert_eq!(bytes[128..448], *play.samples);
    assert_eq!(bytes[448..512], [0; 64]);
    assert_eq!(bytes[512..], [0x67; 128]);
}

proptest::proptest! {
    #[test]
    fn narrowband_slot_and_sample_count(slot in 0u32..=64, frames in 0usize..=160) {
        let s = host();
        let mut pool = Pool::new(&s);
        let mut c = narrowband(&s, &mut pool);
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        let samples = vec![0x3c; frames * 2];
        let offset = slot * 128;
        let play = Play { offset, channels: 1, samples: &samples };
        let blocks = frames.div_ceil(64);
        s.clear_trace();
        let sent = client.push(&s, NARROW.path, None, Some(play));
        let trace = s.records();
        if slot as usize + blocks.max(1) <= 64 {
            proptest::prop_assert_eq!(sent, Ok(true));
            proptest::prop_assert_eq!(client.step(&s), Ok(Step::Event));
            let injected = s.with_device(|m,_| m.session(APP).injected.clone());
            proptest::prop_assert_eq!(injected, [(id::HOST_TX, samples)]);
            let syncs: Vec<_> = trace.iter()
                .filter_map(|r| r.record.dma())
                .filter(|d| d.op == DmaOp::SyncForDevice)
                .map(|d| (d.offset, d.len)).collect();
            let expected = (blocks != 0).then_some((offset as usize, blocks * 128));
            proptest::prop_assert!(syncs.iter().copied().eq(expected));
        } else {
            proptest::prop_assert_eq!(sent,Err(Error::Invalid(Invalid::Memory)));
            proptest::prop_assert_eq!(probe::query::count(&trace, |r| r.dma().is_some()), 0);
        }
        s.run(client.stop(&s)).unwrap();
    }
}
