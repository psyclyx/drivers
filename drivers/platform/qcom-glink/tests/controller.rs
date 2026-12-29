//! End-to-end GLINK and APR traffic.
mod common;
use common::{LEN, ROUTE, TARGET, channel, fast, world, world_with};
use hw::{NopHal, dma::HostDma, testing::ZeroMmio, time::ms};
use ipc::Packet;
use qcom_glink::{
    ChannelState, Controller, Error, Event, Fault, Invalid, Name, Signals, Slot, State, Wait,
    wire::Command,
};
use qcom_glink_model::{Fault as Injection, Message, ModelConfig};
use sim::DMA_BASE;

#[test]
fn interleaved_apr_and_router() {
    let mut w = world_with(ModelConfig {
        echo: false,
        ..ModelConfig::default()
    });
    let mut audio = [0; 256];
    let mut router = [0; 100];
    let mut audio_slots = [Slot::new(&mut audio)];
    let mut router_slots = [Slot::new(&mut router)];
    let mut channels = [
        channel(apr::AUDIO_CHANNEL, &mut audio_slots),
        channel(b"IPCRTR", &mut router_slots),
    ];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    w.connect(&mut c, 1);
    assert_eq!(c.channel(0).unwrap().ids(), (1, Some(49)));
    assert_eq!(c.find(b"IPCRTR"), Some(1));
    assert_eq!(c.features(), 1);
    let request = apr::Header::adsp(apr::service::CORE, 0, 0, 42, 0x0001_290c);
    let mut cmd = [0; 20];
    request.write(&mut cmd, 0).unwrap();
    let mut reply = [0; 28];
    request.result(&mut reply, 0).unwrap();
    let mut incoming = [0; 48];
    {
        let mut port = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        assert_eq!(port.try_send(&cmd), Ok(true));
    }
    w.s.with_device(|m, _| assert_eq!(m.peer.received, [(1, cmd.to_vec())]));
    w.post(&Message::data(50, 1, true, b"other", 0));
    w.post(&Message::data(49, 1, true, &reply, 0));
    assert_eq!(w.ipcc.irq_handle().unwrap().take_irq(), Ok(Some(ROUTE)));
    {
        let mut port = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        let n =
            w.s.run(ipc::recv(
                &mut port,
                &w.s,
                &mut incoming,
                hw::Bound::new(ms(20), ms(1)),
            ))
            .unwrap();
        assert_eq!(
            apr::Packet::parse(&incoming[..n])
                .unwrap()
                .reply_to(request),
            Ok(Some(apr::Reply::Result(0)))
        );
    }
    assert_eq!(c.channel(1).unwrap().pending(), Some(5));
    let mut router_port = c.port(&w.s, w.memory.memory().unwrap(), 1).unwrap();
    assert_eq!(
        router_port.try_recv(&mut [0; 4]),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(router_port.try_recv(&mut incoming), Ok(Some(5)));
    assert_eq!(&incoming[..5], b"other");
    assert_eq!(c.stop(&w.s), Err(Error::Invalid(Invalid::Busy)));
    for i in [0, 1] {
        w.s.run(c.close(&w.s, w.memory.memory().unwrap(), i))
            .unwrap();
        assert_eq!(c.channel(i).unwrap().state(), ChannelState::Closed);
    }
    c.stop(&w.s).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn fragmented_messages_wrap_across_both_fifos() {
    let mut w = world_with(ModelConfig {
        fragment: 47,
        ..ModelConfig::default()
    });
    let mut storage = [0; 256];
    let mut stage = [0; 192];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"test", &mut slots).with_staging(&mut stage)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    let mut bytes = [0; 256];
    for i in 0..7 {
        let payload = (0u8..217).map(|n| n + i).collect::<Vec<_>>();
        let mem = w.memory.memory().unwrap();
        let mut port = c.port(&w.s, mem, 0).unwrap();
        assert!(port.try_send(&payload).unwrap());
        assert!(c.channel(0).unwrap().transmitting());
        assert_eq!(c.request_close(0), Err(Error::Invalid(Invalid::Busy)));
        w.s.run(c.flush(&w.s, mem, 0)).unwrap();
        let mut port = c.port(&w.s, mem, 0).unwrap();
        assert_eq!(
            w.s.run(ipc::recv(&mut port, &w.s, &mut bytes, fast().timeouts.send)),
            Ok(217)
        );
        assert_eq!(&bytes[..217], payload);
    }
    w.s.with_device(|m, _| {
        assert_eq!(m.peer.received.len(), 7);
        assert_eq!(
            m.peer
                .log
                .iter()
                .filter(|f| f.command == Command::Continuation)
                .count(),
            21
        );
        assert_eq!(
            m.peer
                .log
                .iter()
                .filter(|f| f.command == Command::RxDoneReuse)
                .count(),
            7
        );
    });
}
#[test]
fn intents_of_no_bytes_are_for_zero_copy() {
    let mut w = world_with(ModelConfig {
        offer: 0,
        ..ModelConfig::default()
    });
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"flow", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    // The order in which 6.12 offers its own.
    w.post(&Message::intents(
        49,
        &[(0, 1), (0, 2), (1024, 3), (1024, 4), (1024, 5)],
    ));
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().credits(), 3);
    w.post(&Message::control(Command::IntentRequest, 49, 0));
    w.drain(&mut c);
    w.s.with_device(|m, _| {
        assert_eq!(
            m.peer.log.last(),
            Some(&Message::control(Command::IntentRequestAck, 1, 0))
        );
    });
    let mut p = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
    let bound = fast().timeouts.send;
    w.s.run(ipc::send(&mut p, &w.s, b"hello", bound)).unwrap();
    assert_eq!(w.s.run(ipc::recv(&mut p, &w.s, &mut [0; 20], bound)), Ok(5));
}
#[test]
fn single_use_intent_requests_grant_and_deny() {
    let mut w = world_with(ModelConfig {
        reuse: false,
        offer: 0,
        ..ModelConfig::default()
    });
    let mut storage = [0; 64];
    let mut reserve = [0; 128];
    let mut slots = [Slot::new(&mut storage), Slot::reserve(&mut reserve)];
    let mut channels = [channel(b"flow", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    assert_eq!(c.features(), 0);
    assert_eq!(c.channel(0).unwrap().credits(), 0);
    let mem = w.memory.memory().unwrap();
    let mut p = c.port(&w.s, mem, 0).unwrap();
    w.s.run(ipc::send(&mut p, &w.s, b"hello", fast().timeouts.send))
        .unwrap();
    assert_eq!(
        w.s.run(ipc::recv(&mut p, &w.s, &mut [0; 20], fast().timeouts.send)),
        Ok(5)
    );
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().credits(), 0);
    w.post(&Message::control(Command::IntentRequest, 49, 100));
    w.drain(&mut c);
    w.s.with_device(|m, _| {
        assert!(m.peer.log.iter().any(|msg| msg.command == Command::RxDone));
        assert_eq!(
            m.peer.log.last(),
            Some(&Message::control(Command::IntentRequestAck, 1, 1))
        );
        assert!(m.peer.log.contains(&Message::intents(1, &[(128, 2)])));
        m.inject(Injection::Deny);
    });
    let mut p = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
    assert!(!p.try_send(b"request").unwrap());
    assert_eq!(p.try_send(b"request"), Err(Error::Device(Fault::Denied)));
}
#[test]
fn smallest_sufficient_intent_and_modem_lines() {
    let mut w = world_with(ModelConfig {
        echo: false,
        offer: 0,
        ..ModelConfig::default()
    });
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"flow", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    w.post(&Message::intents(49, &[(128, 91), (10, 92), (5, 93)]));
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().credits(), 3);
    assert!(
        c.port(&w.s, w.memory.memory().unwrap(), 0)
            .unwrap()
            .try_send(b"packet")
            .unwrap()
    );
    w.s.with_device(|m, _| assert_eq!(m.peer.log.last().unwrap().arg, 92));
    let lines = Signals::transmit(6);
    assert!(
        c.signals(&w.s, w.memory.memory().unwrap(), 0, lines)
            .unwrap()
    );
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().signals().received(), 0x126);
}
#[test]
fn blocked_fifo_sends_one_reserved_read_notification() {
    let mut w = world_with(ModelConfig {
        echo: false,
        ..ModelConfig::default()
    });
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"flow", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    w.s.with_device(|m, _| m.inject(Injection::Pause));
    let mem = w.memory.memory().unwrap();
    for _ in 0..(fast().fifo - 16) / 8 {
        assert!(c.signals(&w.s, mem, 0, Signals(2)).unwrap());
    }
    for _ in 0..4 {
        assert!(!c.signals(&w.s, mem, 0, Signals(2)).unwrap());
    }
    w.s.with_device(|m, cx| {
        m.peer.paused = false;
        m.peer.silent = true;
        m.service(cx);
        assert_eq!(
            m.peer
                .log
                .iter()
                .filter(|v| v.command == Command::ReadNotify)
                .count(),
            1
        );
    });
    assert!(c.signals(&w.s, mem, 0, Signals(7)).unwrap());
}
#[test]
fn failed_frame_and_remote_reset() {
    let mut w = world();
    let mut slot = [0; 16];
    let mut slots = [Slot::new(&mut slot)];
    let mut channels = [channel(b"test", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    w.post(&Message::data(49, 1, true, b"abc", 3));
    w.post(&Message::data(49, 1, false, b"de", 0));
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Ok(Event::Progress)
    );
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Err(Error::Device(Fault::Fragment))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.generation(), 1);
    c.after_reset(&w.s);
    assert_eq!(c.generation(), 1);
    assert_eq!(c.channel(0).unwrap().state(), ChannelState::Closed);
    // The peer clears its own cursors when it starts. Ours have to be clear by
    // then.
    let cursors = |w: &qcom_glink_model::Shared| {
        let mut b = [0; 16];
        w.s.with_bus(|bus| bus.read(w.desc.bus_addr(), &mut b));
        [1, 2].map(|i| u32::from_le_bytes(b[4 * i..][..4].try_into().unwrap()))
    };
    assert!(cursors(&w).iter().all(|&at| at != 0));
    w.s.run(c.rewind_smem(&w.s, &mut w.memory, TARGET)).unwrap();
    assert_eq!(cursors(&w), [0, 0]);
    w.s.with_bus(|bus| bus.write(w.desc.bus_addr(), &[0; 32]));
    w.s.run(c.start_smem(&w.s, &mut w.memory, TARGET)).unwrap();
    w.s.run(c.wait_fifo(&w.s, &mut w.memory)).unwrap();
    w.connect(&mut c, 0);
    assert_eq!(c.generation(), 2);
    assert_eq!(
        c.port(&w.s, w.memory.memory().unwrap(), 0)
            .unwrap()
            .generation(),
        Some(2)
    );
    w.post(&Message::control(Command::Version, 1, 1));
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Err(Error::Device(Fault::Reset))
    );
}
#[test]
fn unsolicited_open_and_close() {
    let mut w = world();
    let mut slot = [0; 64];
    let mut slots = [Slot::new(&mut slot)];
    let mut channels = [channel(b"known", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.drain(&mut c);
    w.s.with_device(|m, _| m.inject(Injection::Silent));
    w.post(&Message::open(22, b"other"));
    let name = Name::new(b"other").unwrap();
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Ok(Event::Unbound(name, 22))
    );
    c.accept(0, name, 22).unwrap();
    w.drain(&mut c);
    w.post(&Message::control(Command::OpenAck, 1, 0));
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().ids(), (1, Some(22)));
    w.post(&Message::control(Command::Close, 22, 0));
    w.drain(&mut c);
    w.post(&Message::control(Command::CloseAck, 1, 0));
    w.drain(&mut c);
    assert_eq!(c.channel(0).unwrap().state(), ChannelState::Closed);
}
#[test]
fn no_response_timeout_and_cursor_bounds() {
    let mut w = world();
    let mut slot = [0; 64];
    let mut slots = [Slot::new(&mut slot)];
    let mut channels = [channel(b"test", &mut slots)];
    w.s.with_device(|m, _| m.inject(Injection::Silent));
    let mut c = w.begin(&mut channels);
    assert!(matches!(
        w.s.run(c.connect(&w.s, w.memory.memory().unwrap(), 0)),
        Err(Error::Timeout {
            waiting_for: Wait::Open,
            ..
        })
    ));
    w.s.with_bus(|b| b.write_u32_le(w.desc.bus_addr().offset(12), 514));
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Err(Error::Device(Fault::Cursor))
    );
}
#[test]
fn futures() {
    let h = NopHal;
    let mut mem = qcom_smem::Controller::new(
        ZeroMmio,
        HostDma::new([0; LEN], DMA_BASE),
        qcom_smem::Config::APPS,
    )
    .unwrap();
    let mut ipc = qcom_ipcc::Controller::new(ZeroMmio, qcom_ipcc::Config::MPROC).unwrap();
    ipc.start(&h).unwrap();
    let mut slot = [0; 64];
    let mut slots = [Slot::new(&mut slot)];
    let mut channels = [channel(b"test", &mut slots)];
    let mut c = Controller::new(ipc.doorbell(ROUTE).unwrap(), fast(), &mut channels).unwrap();
    let mut bytes = HostDma::new([0; LEN], DMA_BASE);
    {
        let f = c.start_smem(&h, &mut mem, TARGET);
        hw::testing::assert_send(&f);
        println!("start_smem {}", size_of_val(&f));
    }
    {
        let f = c.wait_fifo(&h, &mut mem);
        hw::testing::assert_send(&f);
        println!("wait_fifo {}", size_of_val(&f));
    }
    {
        let f = c.connect(&h, &mut bytes, 0);
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
    {
        let f = c.close(&h, &mut bytes, 0);
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }
    {
        let f = c.flush(&h, &mut bytes, 0);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
}

#[test]
fn partial_publication_waits_for_complete_frame() {
    let mut w = world();
    let mut bytes = [0; 64];
    let mut slots = [Slot::new(&mut bytes)];
    let mut channels = [channel(b"test", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    let desc = w.desc.bus_addr();
    let start = w.s.with_bus(|bus| bus.read_u32_le(desc.offset(8)));
    w.post(&Message::data(49, 1, true, b"partial", 0));
    let full = w.s.with_bus(|bus| {
        let end = bus.read_u32_le(desc.offset(12));
        bus.write_u32_le(desc.offset(12), start + 16);
        end
    });
    assert_eq!(c.pump(&w.s, w.memory.memory().unwrap()), Ok(Event::Idle));
    w.s.with_bus(|bus| {
        assert_eq!(bus.read_u32_le(desc.offset(8)), start);
        bus.write_u32_le(desc.offset(12), full);
    });
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Ok(Event::Message(0))
    );
    assert_eq!(c.channel(0).unwrap().pending(), Some(7));
}

#[test]
fn remote_reuses_a_buffer_only_after_release() {
    let mut w = world();
    let mut buf = [0; 16];
    let mut slots = [Slot::new(&mut buf)];
    let mut channels = [channel(b"echo", &mut slots)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    for n in 0u8..3 {
        assert!(
            c.port(&w.s, w.memory.memory().unwrap(), 0)
                .unwrap()
                .try_send(&[n; 5])
                .unwrap()
        );
        w.drain(&mut c);
        assert_eq!(c.channel(0).unwrap().pending(), Some(5));
    }
    let mut dst = [0; 5];
    for n in 0u8..3 {
        let mut p = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        assert_eq!(p.try_recv(&mut dst), Ok(Some(5)));
        assert_eq!(dst, [n; 5]);
    }
}

#[test]
fn smem_remote_fifo_can_arrive_after_version_offer() {
    let mut w = world();
    let mut buf = [0; 32];
    let mut slots = [Slot::new(&mut buf)];
    let mut channels = [channel(b"echo", &mut slots)];
    let mut c = Controller::new(w.bell(), fast(), &mut channels).unwrap();
    let mapping = w.s.alloc(LEN, 4096);
    let base = hw::DmaBuffer::bus_addr(&mapping);
    let mut memory =
        qcom_smem::Controller::new(w.s.mmio(), mapping, qcom_smem::Config::APPS).unwrap();
    w.s.with_bus(|b| qcom_glink_model::firmware::partitioned(b.region_mut(base), &[2], 512));
    w.s.run(memory.start(&w.s)).unwrap();
    w.s.with_device(|m, _| m.peer.paused = true);
    w.s.run(c.start_smem(&w.s, &mut memory, TARGET)).unwrap();
    assert!(!w.s.run(c.discover(&w.s, &mut memory)).unwrap());
    assert!(matches!(
        w.s.run(c.wait_fifo(&w.s, &mut memory)),
        Err(Error::Timeout {
            waiting_for: Wait::Fifo,
            ..
        })
    ));
    let desc = w.s.run(memory.get(&w.s, TARGET, 478)).unwrap().unwrap();
    let tx = w.s.run(memory.get(&w.s, TARGET, 479)).unwrap().unwrap();
    let rx = w.s.run(memory.ensure(&w.s, TARGET, 480, 512)).unwrap();
    w.s.with_device(|m, cx| {
        m.bind_smem(base, desc, tx, rx);
        m.peer.paused = false;
        m.service(cx);
    });
    w.s.run(c.wait_fifo(&w.s, &mut memory)).unwrap();
    assert_eq!(
        c.pump(&w.s, w.memory.memory().unwrap()),
        Err(Error::Invalid(Invalid::Memory))
    );
    w.s.run(c.connect(&w.s, memory.memory().unwrap(), 0))
        .unwrap();
}
