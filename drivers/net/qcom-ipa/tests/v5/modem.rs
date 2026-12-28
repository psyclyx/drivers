//! The longer memory description and a modem restart under traffic.
use super::*;
use hw::Bound;
use ipc::qmi::Step;
use qcom_gsi::{Remote, RemoteOp, regs::GENERIC_CMD};
use qcom_ipa::{
    Delay,
    modem::{
        DESCRIBE_BYTES, Request, State as Session,
        recovery::{Phase, Recovery, Restart},
    },
};
use qcom_ipa_model::modem::{PEER, Peer, connect, loaded, registration};
use qmi::ipa::{Counters, Extended, Span};

#[test]
fn handshake_describes_local_and_shared_memory() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (c, _) = f::boot(&s, &pipes);
    let shared = Span {
        start: 0,
        size: soc::SHARED,
    };
    let periodic = Span {
        start: 0x81c0_4000,
        size: 2048,
    };
    let all = c
        .describe(3, Some(CONTROL_DOWN.id), Some(shared), Some(periodic))
        .unwrap();
    assert_eq!(all.init, c.modem(3, Some(CONTROL_DOWN.id)).unwrap());
    assert_eq!(
        all.counters,
        Some(Counters {
            start: 0x1e50,
            size: 3056,
            first: 64,
            last: 254
        })
    );
    assert_eq!(all.init.route_v4.unwrap().end, 10);
    let headers = all.init.headers.unwrap();
    assert_eq!((headers.start, headers.end), (0x8c8, 0xb07));
    let mut bytes = [0; DESCRIBE_BYTES];
    assert!(all.write(&mut bytes, 1).unwrap() <= DESCRIBE_BYTES);

    let mut link = connect(PEER.node);
    let mut client = Peer::default();
    let mut socket = ipc_model::Socket::new(10, 2048);
    assert!(socket.post(PEER, &registration(1)).unwrap());
    assert!(socket.post(PEER, &loaded(2, true)).unwrap());
    link.begin(&s, Request::Describe(&all)).unwrap();
    s.run(link.wait(&s, Bound::new(us(500), us(10)), |link| {
        if link.client(&mut client, &s, |_| {})? == Step::Reply {
            link.complete(&s)?;
        }
        link.server(&mut socket, &s)?;
        Ok(())
    }))
    .unwrap();
    assert_eq!(link.state(), Session::Ready);
    assert_eq!(client.description, Some(all));
    assert!(link.begin(&s, Request::Describe(&all)).is_err());
    // Older firmware gets the shorter form, with nothing in the new fields.
    let plain = Extended {
        init: all.init,
        ..Extended::default()
    };
    assert_ne!(plain, all);
}

#[test]
fn restart_halts_the_modem_and_keeps_the_host_running() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let mut config = f::config(&pipes);
    // The device tree asks for flow control instead of an endpoint delay.
    config.delay = Delay::Flow;
    let sram = Window::new(s.mmio(), SRAM);
    let mut c = Controller::versioned(s.mmio(), sram, config, Version::V5_5).unwrap();
    let mut g = qcom_gsi::Controller::versioned(
        Window::new(s.mmio(), GSI),
        qcom_gsi::Config::LINUX,
        qcom_gsi::Version::V5,
    );
    c.configure(&s).unwrap();
    s.run(g.handoff(&s)).unwrap();
    s.run(c.wait_uc(&s)).unwrap();
    c.handoff(&s, &g).unwrap();
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut buffers = pool::<1>(&s, 512);
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut buffers);
    s.with_device(|m, _| {
        m.aggregate(high(WAN_DOWN.id) | high(URGENT_DOWN.id));
        m.gsi.commands.clear();
    });
    let managed = 1 << WAN_UP.id | 1 << URGENT_UP.id;
    let plan = Restart {
        managed,
        close: 1 << WAN_DOWN.id,
        close_high: 1 << (URGENT_DOWN.id - 32),
        ..Restart::new(soc::MODEM, 77)
    };
    for bad in [
        Restart {
            close_high: 1 << 3,
            ..plan
        },
        Restart {
            tag: 1 << 36,
            ..plan
        },
    ] {
        assert!(Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, bad).is_err());
    }
    let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, plan).unwrap();
    s.run(recovery.finish(&s, |_| panic!("record"))).unwrap();
    assert_eq!(recovery.phase(), Phase::Done);
    assert_eq!(c.active_wide(), Ok(0));
    let m = s.mmio();
    for id in [18, 19, 20, 21, 22] {
        assert_eq!(m.read(at(v5::ENDP_INIT_HOL_BLOCK_EN, id)), 1);
    }
    for id in [WAN_UP.id, URGENT_UP.id, 5, 12, 13, 15] {
        assert_eq!(m.read(at(v5::ENDP_STATUS, id)), 0);
    }
    let issued: Vec<_> = s.with_device(|m, _| {
        m.gsi
            .commands
            .iter()
            .filter_map(|&(r, v)| (r == GENERIC_CMD).then_some(v))
            .collect()
    });
    let word = |channel, op| Remote::new(soc::MODEM, channel, op).encode().unwrap();
    // Endpoints 5, 12, 13 and 15 own channels 8, 0, 1 and 2.
    let producers = [8, 0, 1, 2];
    let mut expected: Vec<_> = producers
        .map(|ch| word(ch, RemoteOp::EnableFlow))
        .into_iter()
        .collect();
    expected.extend([8, 0, 1, 2, 3, 4, 5, 6, 7].map(|ch| word(ch, RemoteOp::Halt)));
    expected.extend(producers.map(|ch| word(ch, RemoteOp::DisableFlow)));
    assert_eq!(issued, expected);
    s.with_device(|m, _| {
        for (offset, size) in [(0x888, 0x240), (0xcc0, 0xb20), (0x2e78, 0xd48)] {
            let at = RESERVED + offset;
            assert!(m.sram[at..at + size].iter().all(|&b| b == 0));
        }
    });
    c.rearm_modem(soc::MODEM, 0).unwrap();
    c.restore_status(managed).unwrap();
    assert_eq!(
        m.read(at(v5::ENDP_STATUS, URGENT_UP.id)),
        1 | u32::from(MODEM_UPLINK) << 1 | 1 << 9
    );
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn external_rings_are_refused() {
    use hw::{BusAddr, Segment};
    use qcom_gsi::{
        Prefetch,
        offload::{Link, Peer as Ring, Xdci},
    };
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (c, _) = f::boot(&s, &pipes);
    let link = Link {
        channel: WAN_UP.channel,
        event: 9,
        prefetch: Prefetch::Smart,
        threshold: 3,
    };
    let peer = Ring::Usb(Xdci {
        producer: true,
        trbs: Segment::new(BusAddr(0x2_0000_4000), 256),
        command: BusAddr(0x1_0000_3210),
        count: BusAddr(0x1_0000_1240),
        kilobytes: 8,
        resource: 0,
    });
    assert_eq!(
        qcom_ipa::external::External::new(&c, WAN_UP.id, link, peer).map(|_| ()),
        Err(Unsupported::Version.into())
    );
}
