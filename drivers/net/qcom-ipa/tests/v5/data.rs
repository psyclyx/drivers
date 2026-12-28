//! Uplink, aggregated downlink, the low-latency pair and MAP commands.
use super::*;
use hw::ByteSource;
use ipc::Packet;
use qcom_ipa::data::control::Link;
use qmap::{Checksum, Envelope, Metadata, Mode, control::Header};

/// One downlink record with the checksum result header.
fn record(mux: u8, body: &[u8]) -> Vec<u8> {
    let check = Checksum::read([Checksum::TYPE << 1, 0x80, 0, 0]).unwrap();
    let pad = qmap::padding(body.len(), 4).unwrap();
    let frame = Envelope::new(mux, false, Metadata::Check(check), body.len(), pad).unwrap();
    let mut out = vec![0; frame.size()];
    frame.write(body, &mut out).unwrap();
    out
}
fn deliver(s: &System, row: soc::Row, bytes: &[u8]) {
    s.with_device(|m, cx| assert!(m.raw(cx, row.id, bytes)));
}

#[test]
fn a_call_moves_packets_both_ways_on_both_pairs() {
    exercise(|s, _, _, p| {
        for round in 0..20u8 {
            // Uplink: one packet per descriptor, to the modem's routes.
            for (q, row) in [(&mut p.up, WAN_UP), (&mut p.fast_up, URGENT_UP)] {
                let packet = record(1, &[round; 41]);
                q.send(s, 0, 0, &packet).unwrap();
                let done = q.poll(s).unwrap().unwrap();
                assert_eq!((done.endpoint, done.slot), (row.id, 0));
                assert!(done.code.success());
                s.with_device(|m, _| {
                    let out = m.output.pop_front().unwrap();
                    assert_eq!((out.source, out.bytes), (row.id, packet));
                });
            }
            // Downlink: several records in one buffer, on endpoint 33 too.
            let mut aggregate = Vec::new();
            for i in 0..4u8 {
                aggregate.extend(record(1 + i, &vec![round ^ i; 60 + usize::from(i)]));
            }
            deliver(s, WAN_DOWN, &aggregate);
            deliver(s, URGENT_DOWN, &aggregate);
            deliver(s, WAN_COALESCED, &aggregate[..68]);
            check(p.down.poll(s).unwrap().unwrap(), WAN_DOWN, round, 4, |d| {
                records(&p.down.frame(d).unwrap())
            });
            p.down.post(s, 0, 0).unwrap();
            check(
                p.down.poll(s).unwrap().unwrap(),
                WAN_COALESCED,
                round,
                1,
                |d| records(&p.down.frame(d).unwrap()),
            );
            p.down.post(s, 1, 1).unwrap();
            check(
                p.fast_down.poll(s).unwrap().unwrap(),
                URGENT_DOWN,
                round,
                4,
                |d| records(&p.fast_down.frame(d).unwrap()),
            );
            p.fast_down.post(s, 0, 0).unwrap();
        }
    });
}
fn records(src: &(impl ByteSource + ?Sized)) -> Vec<(u8, Vec<u8>)> {
    Mode::V5
        .frames(src)
        .map(|frame| {
            let frame = frame.unwrap();
            let mut body = vec![0; frame.payload().len()];
            frame.payload().copy(&mut body).unwrap();
            (frame.header().mux, body)
        })
        .collect()
}
fn check(
    done: qcom_ipa::Delivery,
    row: soc::Row,
    round: u8,
    count: usize,
    read: impl FnOnce(usize) -> Vec<(u8, Vec<u8>)>,
) {
    assert_eq!(done.endpoint, row.id);
    assert!(done.code.success());
    let got = read(done.slot);
    assert_eq!(got.len(), count);
    for (i, (mux, body)) in got.into_iter().enumerate() {
        assert_eq!(mux, 1 + i as u8);
        assert_eq!(body, vec![round ^ i as u8; 60 + i]);
    }
}

#[test]
fn close_and_drain_reach_every_consumer() {
    exercise(|s, c, _, p| {
        let open = high(WAN_DOWN.id) | high(URGENT_DOWN.id);
        s.with_device(|m, _| m.aggregate(open));
        assert_eq!(c.active(), Ok(1 << WAN_DOWN.id));
        assert_eq!(c.active_wide(), Ok(open));
        s.run(c.close_wide(s, high(URGENT_DOWN.id))).unwrap();
        assert_eq!(c.active_wide(), Ok(high(WAN_DOWN.id)));
        s.run(c.close(s, 1 << WAN_DOWN.id)).unwrap();
        assert_eq!(c.active_wide(), Ok(0));
        // A stuck aggregate above endpoint 31 is not mistaken for progress.
        s.with_device(|m, _| {
            m.aggregate(open);
            m.stall_close = true;
        });
        assert!(matches!(
            s.run(c.close_wide(s, high(URGENT_DOWN.id))),
            Err(Error::Timeout { .. })
        ));
        s.with_device(|m, _| m.stall_close = false);
        s.run(c.close_wide(s, open)).unwrap();

        // The status returns 36 tag bits, so a longer one could never match.
        let last = ipa::status::v5::MAX_TAG;
        assert!(
            s.run(c.drain(s, &mut p.cmd, &mut p.lan, last + 1, |_| {}))
                .is_err()
        );
        assert_eq!(c.draining(), None);
        s.run(c.drain(s, &mut p.cmd, &mut p.lan, last, |_| panic!("record")))
            .unwrap();
    });
}

#[test]
fn map_commands_use_the_routed_pair() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut buffers = pool::<1>(&s, 512);
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut buffers);
    let mut requests = [Slot::new(); 8];
    let mut replies = [Slot::new(); 8];
    let mut up = f::group(&s, s.mmio(), 8, [f::ring(&s, CONTROL_UP, &mut requests)]);
    let mut down = f::group(&s, s.mmio(), 9, [f::ring(&s, CONTROL_DOWN, &mut replies)]);
    for q in [&mut up, &mut down] {
        s.run(g.setup(&s, q)).unwrap();
        s.run(g.start(&s, q)).unwrap();
    }
    let mut txpool = pool::<2>(&s, 64);
    let mut rxpool = pool::<4>(&s, 96);
    let pipe = |row: soc::Row| c.config().pipe(row.id).unwrap();
    let mut tx = Data::new(up, [pipe(CONTROL_UP)], &mut txpool).unwrap();
    let mut rx = Data::new(down, [pipe(CONTROL_DOWN)], &mut rxpool).unwrap();
    {
        let mut link = Link::new(&s, &mut tx, &mut rx).unwrap();
        for id in 0..9 {
            let mut bytes = [0; 64];
            let n = Header::request(56, id)
                .write(7, b"control", &mut bytes)
                .unwrap();
            assert_eq!(link.try_send(&bytes[..n]), Ok(true));
            s.with_device(|m, _| {
                let out = m.output.pop_front().unwrap();
                // No direct target. The modem's own route picks one.
                assert_eq!((out.source, out.destination), (CONTROL_UP.id, None));
                assert_eq!(out.bytes, bytes[..n]);
            });
            link.reap().unwrap().unwrap();
            deliver(&s, CONTROL_DOWN, &bytes[..n]);
            let mut reply = [0; 64];
            assert_eq!(link.try_recv(&mut reply), Ok(Some(n)));
            assert_eq!(reply[..n], bytes[..n]);
        }
    }
    for q in [&mut tx, &mut rx] {
        s.run(g.release(&s, q.queue_mut())).unwrap();
        while q.cancelled().unwrap().is_some() {}
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn the_direct_command_producer_is_only_for_the_older_engine() {
    let mut pipes = f::pipes();
    pipes[5] = Pipe::ap(
        CONTROL_UP.id,
        CONTROL_UP.channel,
        qcom_ipa::data::control::producer(CONTROL_UP.group, MODEM_UPLINK),
    );
    let s = f::system(&pipes);
    let mut requests = [Slot::new(); 8];
    let mut replies = [Slot::new(); 8];
    let up = f::group(&s, s.mmio(), 8, [f::ring(&s, CONTROL_UP, &mut requests)]);
    let down = f::group(&s, s.mmio(), 9, [f::ring(&s, CONTROL_DOWN, &mut replies)]);
    let mut txpool = pool::<1>(&s, 64);
    let mut rxpool = pool::<1>(&s, 64);
    let mut tx = Data::new(up, [pipes[5]], &mut txpool).unwrap();
    let mut rx = Data::new(down, [pipes[6]], &mut rxpool).unwrap();
    assert!(Link::new(&s, &mut tx, &mut rx).is_err());
    assert_eq!(rx.queue().pending(), 0);
}
