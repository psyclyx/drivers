//! Timer-paced AFE periods and physical DTMF generation.
mod common;
use common::{Memory, config, endpoint, iface, sim};
use hw::{
    Fence,
    time::{ms, us},
};
use probe::{DmaOp, Record};
use q6::{
    Service, Tone,
    afe::{self, ProxyDai, ProxyEvent, ProxyStatus, Pulse},
    memory::opcodes,
};
use q6audio::{
    Client, DeviceState, Error, Fault, FrontEnd, Invalid, Payload, Result, State,
    proxy::{Event, Period, Stream},
};
use q6audio_model::{Fault as Inject, Model, Port};
use sim::{Sim, SimDma};

type Audio<'a> = Stream<'a, SimDma<Model>>;
fn new<'a>(s: &Sim<Model>, dai: ProxyDai, slots: &'a mut [Period]) -> Audio<'a> {
    Stream::new(
        s.alloc(4096, 4096),
        dai.linux(16_000, 2, 320).unwrap(),
        slots,
    )
    .unwrap()
}
fn ready<'a>(
    s: &Sim<Model>,
    client: &mut Client<'_, '_, Port<'_>>,
    dai: ProxyDai,
    slots: &'a mut [Period],
) -> Audio<'a> {
    let mut pcm = new(s, dai, slots);
    s.run(pcm.open(s, client)).unwrap();
    assert_eq!(pcm.state(), DeviceState::Running);
    assert!(!pcm.active());
    let notice = client.receive(s).unwrap().unwrap();
    assert_eq!(
        pcm.complete(s, client.channel(), notice),
        Ok(Some(Event::Status(ProxyEvent::Start)))
    );
    assert!(pcm.active());
    pcm
}

#[test]
fn limits_and_stride() {
    let s = sim();
    let cfg = ProxyDai::Capture.linux(48_000, 1, 256).unwrap();
    for n in [0, 1, 3, 385] {
        let mut first = vec![Period::EMPTY; n];
        assert!(matches!(
            Stream::new(s.alloc(4096, 4096), cfg, &mut first),
            Err(Error::Invalid(Invalid::Period))
        ));
    }
    let mut last = [Period::EMPTY; 384];
    let full = Stream::new(s.alloc(384 * 256, 4096), cfg, &mut last).unwrap();
    assert_eq!(full.interval().as_nanos(), 2_666_667);
    assert_eq!(full.media(), cfg);
    assert!(full.into_buffer().is_ok());
    let mut slots = [Period::EMPTY; 4];
    for stride in [0, 224, 257, 2048, u32::MAX - 31] {
        assert!(Stream::with_stride(s.alloc(4096, 4096), cfg, &mut slots, stride).is_err());
    }
}

#[test]
fn duplex_and_independent_capture_ports() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut rx = [Period::EMPTY; 4];
    let mut tx = rx;
    let mut rx2 = rx;
    let mut one = ready(&s, &mut client, ProxyDai::Capture, &mut rx);
    let mut playback = ready(&s, &mut client, ProxyDai::Playback, &mut tx);
    let mut two = ready(&s, &mut client, ProxyDai::Capture2, &mut rx2);
    assert_eq!(client.channel().owned(), 9);
    assert_eq!(one.interval(), ms(5));
    s.with_device(|m, _| {
        m.config().hold_data = true;
        m.input.extend([3; 320]);
        m.input.extend([8; 320]);
    });
    let first = one.try_read(&s, &mut client).unwrap().unwrap();
    let second = two.try_read(&s, &mut client).unwrap().unwrap();
    let out = playback
        .try_write(&s, &mut client, &[5; 320])
        .unwrap()
        .unwrap();
    assert_eq!(
        playback.try_read(&s, &mut client),
        Err(Error::Invalid(Invalid::Direction))
    );
    assert_eq!(
        two.try_write(&s, &mut client, &[5; 320]),
        Err(Error::Invalid(Invalid::Direction))
    );
    assert_eq!(
        playback.try_write(&s, &mut client, &[5; 316]),
        Err(Error::Invalid(Invalid::Period))
    );
    s.with_device(|m, _| {
        assert_eq!(m.output, [5; 320]);
        assert_eq!(m.held(), 3);
        for port_id in [2, 1, 0] {
            m.release(port_id);
        }
    });
    let notice = client.receive(&s).unwrap().unwrap();
    assert_eq!(notice.header.source.port, 0);
    assert_eq!(one.complete(&s, client.channel(), notice), Ok(None));
    assert_eq!(
        playback.complete(&s, client.channel(), notice),
        Ok(Some(Event::Returned(out, 0)))
    );
    assert!(playback.release(out).is_err());
    for (port_id, tag, value, pcm) in [(0x2002, second, 8, &mut two), (0x2000, first, 3, &mut one)]
    {
        let notice = client.receive(&s).unwrap().unwrap();
        assert_eq!(notice.header.source.port, port_id);
        assert_eq!(
            pcm.complete(&s, client.channel(), notice),
            Ok(Some(Event::Returned(tag, 0)))
        );
        let mut bytes = [0; 324];
        assert_eq!(pcm.copy(tag, 0, &mut bytes), Ok(320));
        assert_eq!(&bytes[..320], &[value; 320]);
        assert_eq!(&bytes[320..], &[0; 4]);
        assert_eq!(pcm.copy(tag, 319, &mut bytes), Ok(1));
        assert_eq!(
            pcm.copy(tag, 321, &mut bytes),
            Err(Error::Invalid(Invalid::Range))
        );
        pcm.release(tag).unwrap();
    }
    for mut pcm in [one, two, playback] {
        s.run(pcm.close(&s, &mut client)).unwrap();
        assert_eq!(pcm.state(), DeviceState::Stopped);
        assert!(pcm.into_buffer().is_ok());
    }
    assert_eq!(c.owned(), 0);
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert!(m.running.is_empty() && m.proxies.is_empty() && m.maps.is_empty());
    });
}

#[test]
fn cyclic_reuse_requires_release() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = ready(&s, &mut client, ProxyDai::Capture, &mut slots);
    let tags: [_; 4] = core::array::from_fn(|_| pcm.try_read(&s, &mut client).unwrap().unwrap());
    assert_eq!(pcm.occupied(), 4);
    assert_eq!(pcm.try_read(&s, &mut client), Ok(None));
    for tag in tags {
        let n = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            pcm.complete(&s, client.channel(), n),
            Ok(Some(Event::Returned(tag, 0)))
        );
        assert_eq!(pcm.complete(&s, client.channel(), n), Ok(None));
        if tag.slot != 0 {
            pcm.release(tag).unwrap();
        }
    }
    assert_eq!(pcm.occupied(), 1);
    assert_eq!(
        s.run(pcm.close(&s, &mut client)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(pcm.try_read(&s, &mut client), Ok(None));
    pcm.release(tags[0]).unwrap();
    assert_eq!(pcm.release(tags[0]), Err(Error::Invalid(Invalid::Slot)));
    s.with_device(|m, _| m.config().busy = 1);
    assert_eq!(pcm.try_read(&s, &mut client), Ok(None));
    assert_eq!(pcm.occupied(), 0);
    let next = pcm.try_read(&s, &mut client).unwrap().unwrap();
    assert_eq!(next.slot, 0);
    assert_ne!(next.token, tags[0].token);
    let notice = client.receive(&s).unwrap().unwrap();
    pcm.complete(&s, client.channel(), notice).unwrap().unwrap();
    assert!(pcm.copy(tags[0], 0, &mut [0; 320]).is_err());
    pcm.release(next).unwrap();
    s.run(pcm.close(&s, &mut client)).unwrap();
}

#[test]
fn start_stop_and_watermarks() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = new(&s, ProxyDai::Capture, &mut slots);
    s.run(pcm.open(&s, &mut client)).unwrap();
    assert_eq!(
        pcm.try_read(&s, &mut client),
        Err(Error::Invalid(Invalid::State))
    );
    for event in [
        ProxyEvent::Start,
        ProxyEvent::High,
        ProxyEvent::Low,
        ProxyEvent::Stop,
        ProxyEvent::Start,
    ] {
        if client.channel().queued() == 0 {
            assert!(!s.with_device(|m, _| m.proxy_status(0x2002, event)));
            assert!(s.with_device(|m, _| m.proxy_status(0x2000, event)));
        }
        let n = client.receive(&s).unwrap().unwrap();
        assert_eq!(
            n.payload,
            Payload::Proxy(ProxyStatus {
                port: ProxyDai::Capture.port(),
                event
            })
        );
        assert_eq!(
            pcm.complete(&s, client.channel(), n),
            Ok(Some(Event::Status(event)))
        );
        assert_eq!(pcm.active(), event != ProxyEvent::Stop);
        if !pcm.active() {
            assert_eq!(
                pcm.try_read(&s, &mut client),
                Err(Error::Invalid(Invalid::State))
            );
        }
    }
    s.run(pcm.close(&s, &mut client)).unwrap();
    assert_eq!(
        client.pop().unwrap().payload,
        Payload::Proxy(ProxyStatus {
            port: ProxyDai::Capture.port(),
            event: ProxyEvent::Stop
        })
    );
}

#[test]
fn malformed_and_rejected_periods() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = ready(&s, &mut client, ProxyDai::Capture, &mut slots);
    let tag = pcm.try_read(&s, &mut client).unwrap().unwrap();
    let n = client.receive(&s).unwrap().unwrap();
    let mut bad = n;
    bad.header.source.port = 0x2002;
    assert_eq!(
        pcm.complete(&s, client.channel(), bad),
        Err(Error::Device(Fault::Mismatch))
    );
    bad = n;
    bad.payload = Payload::ProxyDone(afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2, 0);
    assert_eq!(
        pcm.complete(&s, client.channel(), bad),
        Err(Error::Device(Fault::Mismatch))
    );
    bad = n;
    bad.generation += 1;
    assert_eq!(
        pcm.complete(&s, client.channel(), bad),
        Err(Error::Invalid(Invalid::Peer))
    );
    assert!(pcm.copy(tag, 0, &mut [0; 320]).is_err());
    assert_eq!(pcm.occupied(), 1);
    pcm.complete(&s, client.channel(), n).unwrap().unwrap();
    pcm.release(tag).unwrap();
    s.with_device(|m, _| m.inject(Inject::Reject(12)));
    let tag = pcm.try_read(&s, &mut client).unwrap().unwrap();
    let n = client.receive(&s).unwrap().unwrap();
    assert_eq!(
        pcm.complete(&s, client.channel(), n),
        Ok(Some(Event::Returned(tag, 12)))
    );
    assert_eq!(pcm.occupied(), 0);
    assert!(pcm.copy(tag, 0, &mut [0; 320]).is_err());
    s.run(pcm.close(&s, &mut client)).unwrap();
}

#[test]
fn retries_keep_accepted_steps() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = new(&s, ProxyDai::Capture2, &mut slots);
    let [map, _, unmap] = opcodes(Service::Afe);
    for (op, owned) in [
        (map, 0),
        (0x0001_00fa, 1),
        (afe::AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER, 1),
        (afe::AFE_PORT_CMD_DEVICE_START, 2),
    ] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(10)));
        assert_eq!(
            s.run(pcm.open(&s, &mut client)),
            Err(Error::Device(Fault::Status(10)))
        );
        assert_eq!(client.channel().owned(), owned);
        assert_eq!(pcm.handle().is_some(), owned != 0);
    }
    s.run(pcm.open(&s, &mut client)).unwrap();
    let n = client.pop().unwrap();
    pcm.complete(&s, client.channel(), n).unwrap().unwrap();
    assert_eq!(client.channel().owned(), 3);
    for (op, owned) in [
        (afe::AFE_PORT_CMD_DEVICE_STOP, 3),
        (afe::AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER, 2),
        (unmap, 1),
    ] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(12)));
        assert_eq!(
            s.run(pcm.close(&s, &mut client)),
            Err(Error::Device(Fault::Status(12)))
        );
        assert_eq!(client.channel().owned(), owned);
        assert_eq!(pcm.active(), owned == 3);
        assert!(pcm.handle().is_some());
    }
    s.run(pcm.close(&s, &mut client)).unwrap();
    assert_eq!(client.channel().owned(), 0);
    s.with_device(|m, _| {
        assert!(m.proxies.is_empty() && m.maps.is_empty());
        for op in [
            map,
            0x0001_00fa,
            afe::AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER,
            afe::AFE_PORT_CMD_DEVICE_START,
            afe::AFE_PORT_CMD_DEVICE_STOP,
            afe::AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER,
            unmap,
        ] {
            assert_eq!(
                m.requests.iter().filter(|r| r.header.opcode == op).count(),
                2
            );
        }
    });
}

#[test]
fn cancellation_does_not_unmap_live_periods() {
    for (opening, op) in [
        (true, opcodes(Service::Afe)[0]),
        (true, afe::AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER),
        (true, afe::AFE_PORT_CMD_DEVICE_START),
        (false, afe::AFE_PORT_CMD_DEVICE_STOP),
        (false, afe::AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER),
        (false, opcodes(Service::Afe)[2]),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut slots = [Period::EMPTY; 4];
        let mut pcm = new(&s, ProxyDai::Playback, &mut slots);
        s.with_device(|m, _| m.inject_on(op, Inject::Missing));
        assert!(
            s.run_within(us(40), async {
                let mut client = c.bind(&mut port);
                pcm.open(&s, &mut client).await.unwrap();
                assert!(!opening);
                pcm.close(&s, &mut client).await.unwrap();
            })
            .is_none()
        );
        assert_eq!(c.state(), State::Failed);
        let mut held = pcm.into_buffer().err().unwrap();
        assert!(held.recover(&s, &c).is_err());
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        held.recover(&s, &c).unwrap();
        assert!(held.into_buffer().is_ok());
    }
}

#[test]
fn lost_data_requires_reset() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = ready(&s, &mut client, ProxyDai::Capture, &mut slots);
    s.with_device(|m, _| m.inject(Inject::Missing));
    let tag = pcm.try_read(&s, &mut client).unwrap().unwrap();
    assert_eq!(client.receive(&s), Ok(None));
    assert!(s.run(pcm.close(&s, &mut client)).is_err());
    let mut pcm = pcm.into_buffer().err().unwrap();
    assert!(pcm.recover(&s, &c).is_err());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    pcm.recover(&s, &c).unwrap();
    assert!(!pcm.active());
    assert_eq!(pcm.occupied(), 0);
    assert!(pcm.release(tag).is_err());
}

fn pulse(duration: u16) -> Pulse {
    Pulse {
        tone: Tone::for_symbol(b'8').unwrap(),
        duration,
        gain: 8080,
    }
}

#[test]
fn tone_duration_replacement_continuation_and_stop() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut fe = FrontEnd::new(endpoint());
    s.run(fe.configure(&s, &mut client, iface())).unwrap();
    assert_eq!(
        s.run(fe.tone(&s, &mut client, Some(pulse(12)))),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(fe.start(&s, &mut client)).unwrap();
    let playing = || s.with_device(|m, _| m.tones.get(&endpoint().id()).map(|p| p.pulse));
    s.run(fe.tone(&s, &mut client, Some(pulse(125)))).unwrap();
    s.advance(ms(124));
    assert_eq!(playing(), Some(pulse(125)));
    s.advance(ms(1));
    assert_eq!(playing(), None);
    s.run(fe.tone(&s, &mut client, Some(pulse(20)))).unwrap();
    s.run(fe.tone(&s, &mut client, Some(pulse(u16::MAX))))
        .unwrap();
    s.advance(ms(70_000));
    assert_eq!(playing(), Some(pulse(u16::MAX)));
    s.with_device(|m, _| m.inject(Inject::Reject(7)));
    assert_eq!(
        s.run(fe.tone(&s, &mut client, None)),
        Err(Error::Device(Fault::Status(7)))
    );
    assert!(playing().is_some());
    s.run(fe.tone(&s, &mut client, None)).unwrap();
    assert_eq!(playing(), None);
    s.run(fe.tone(&s, &mut client, Some(pulse(1000)))).unwrap();
    s.run(fe.stop(&s, &mut client)).unwrap();
    assert_eq!(playing(), None);
    c.stop(&s).unwrap();
}

#[test]
fn dma_order_and_padding() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    for dai in [ProxyDai::Capture, ProxyDai::Playback] {
        let mut slots = [Period::EMPTY; 4];
        let cfg = dai.linux(16_000, 1, 300).unwrap();
        let mut pcm = Stream::new(s.alloc(4096, 4096), cfg, &mut slots).unwrap();
        s.run(pcm.open(&s, &mut client)).unwrap();
        let n = client.pop().unwrap();
        pcm.complete(&s, client.channel(), n).unwrap().unwrap();
        for index in 0..=4 {
            let read = dai == ProxyDai::Capture;
            s.clear_trace();
            let tag = if read {
                pcm.try_read(&s, &mut client)
            } else {
                pcm.try_write(&s, &mut client, &[42; 300])
            }
            .unwrap()
            .unwrap();
            let n = client.receive(&s).unwrap().unwrap();
            pcm.complete(&s, client.channel(), n).unwrap().unwrap();
            if read {
                pcm.copy(tag, 0, &mut [0; 300]).unwrap();
                pcm.release(tag).unwrap();
            }
            let trace = s
                .records()
                .into_iter()
                .map(|r| match r.record {
                    Record::Dma(d) => {
                        assert_eq!((d.offset, d.len), ((index % 4) * 320, 300));
                        Ok(d.op)
                    }
                    Record::Fence(f) => Err(f),
                    other => panic!("unexpected trace {other:?}"),
                })
                .collect::<Vec<_>>();
            if read {
                assert_eq!(
                    trace,
                    [
                        Ok(DmaOp::SyncForDevice),
                        Err(Fence::DmaWrite),
                        Err(Fence::DmaRead),
                        Ok(DmaOp::SyncForCpu),
                        Ok(DmaOp::Read)
                    ]
                );
            } else {
                assert_eq!(
                    trace,
                    [
                        Ok(DmaOp::Write),
                        Ok(DmaOp::SyncForDevice),
                        Err(Fence::DmaWrite)
                    ]
                );
            }
        }
        s.run(pcm.close(&s, &mut client)).unwrap();
        client.pop().unwrap();
    }
}

fn run(at: usize) -> (usize, Result<()>) {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    s.with_device(|m, _| m.vanish_at(at));
    let outcome = s
        .run_within(ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port);
            client.start(&s).await?;
            let mut fe = FrontEnd::new(endpoint());
            fe.configure(&s, &mut client, iface()).await?;
            fe.start(&s, &mut client).await?;
            fe.tone(&s, &mut client, Some(pulse(100))).await?;
            let mut slots = [Period::EMPTY; 4];
            let mut pcm = new(&s, ProxyDai::Playback, &mut slots);
            pcm.open(&s, &mut client).await?;
            let n = client.receive(&s)?.unwrap();
            pcm.complete(&s, client.channel(), n)?.unwrap();
            let tag = pcm.try_write(&s, &mut client, &[9; 320])?.unwrap();
            let n = client.receive(&s)?.unwrap();
            assert_eq!(
                pcm.complete(&s, client.channel(), n)?,
                Some(Event::Returned(tag, 0))
            );
            pcm.close(&s, &mut client).await?;
            fe.tone(&s, &mut client, None).await?;
            fe.stop(&s, &mut client).await?;
            c.stop(&s)
        })
        .unwrap();
    (s.with_device(|m, _| m.accesses), outcome)
}
#[test]
fn removal() {
    let (count, outcome) = run(usize::MAX);
    outcome.unwrap();
    println!("{count} proxy and DTMF packet accesses");
    for n in 1..=count {
        let (attempts, outcome) = run(n);
        assert_eq!(attempts, n);
        assert_eq!(outcome, Err(Error::Gone));
    }
}

#[test]
fn cached_dma_return_cannot_retire_capture_after_withdrawal() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut slots = [Period::EMPTY; 4];
    let mut pcm = ready(&s, &mut client, ProxyDai::Capture, &mut slots);
    let ticket = pcm.try_read(&s, &mut client).unwrap().unwrap();
    let notice = client.receive(&s).unwrap().unwrap();
    c.lost(&s);
    s.clear_trace();
    assert_eq!(
        pcm.complete(&s, &c, notice),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(pcm.occupied(), 1);
    assert!(pcm.copy(ticket, 0, &mut [0; 320]).is_err());
    assert!(pcm.release(ticket).is_err());
    assert!(pcm.recover(&s, &c).is_err());
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Dma(_)))
    );
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    pcm.recover(&s, &c).unwrap();
    assert!(pcm.into_buffer().is_ok());
}
