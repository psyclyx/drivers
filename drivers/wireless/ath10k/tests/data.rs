//! HTT v3 transport and DMA scenarios.
mod common;
use ath10k::{
    Engine, Error, Fault, Flaw, Invalid, Rx, State, Unsupported, Wait,
    htt::{
        self, Attention, Encapsulation, Format, Options, Packet, Reorder, Report, Version,
        wire::{Event, Status},
    },
    regs,
    target::FRAME,
};
use ath10k_model::{Delivery, Fault as Inject, Reception};
use common::*;
use hw::{BusAddr, DmaBuffer, Segment};
use probe::audit;

fn packet(frags: &[Segment], len: u16) -> Packet<'_> {
    Packet {
        fragments: frags,
        len,
        vdev: 2,
        tid: 6,
        mode: Encapsulation::Ethernet,
        options: Options::NO_AGGR,
        checksum: true,
        frequency: None,
    }
}
fn mapped(s: &S, bytes: &[u8]) -> (D, Segment) {
    let mut b = s.alloc(bytes.len().next_multiple_of(4), 4);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, b.len());
    let seg = Segment::new(b.bus_addr(), b.len() as u32);
    (b, seg)
}
fn process(
    s: &S,
    c: &mut C,
    io: &mut Plane,
    deliver: impl FnMut(Report<'_, D>),
) -> ath10k::Result<usize> {
    let mut rx = [0; FRAME];
    let Some(Rx::Htt(body)) = c.poll(s, &mut rx)? else {
        panic!("missing HTT event")
    };
    io.process(s, body, deliver)
}

#[test]
fn setup_and_gathered_transmission() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    assert_eq!(c.state(), State::Running);
    assert_eq!(
        io.version(),
        Some(Version {
            major: 3,
            minor: 52
        })
    );
    assert_eq!(io.tail(), 8);
    let first = [0x44; 60];
    let last = [0x77; 33];
    let (_first, prefix) = mapped(&s, &first);
    let (_last, suffix) = mapped(&s, &last);
    let id = io
        .transmit(&mut c, &s, packet(&[prefix, suffix], 93))
        .unwrap();
    assert_eq!(io.pending(), 1);
    assert_eq!(c.reclaim(&s, Engine::Transmit), Ok(3));
    assert_eq!(io.pending(), 1);
    let mut seen = None;
    let count = process(&s, &mut c, &mut io, |event| {
        let Report::Sent(v) = event else {
            panic!("completion")
        };
        seen = Some(v);
    })
    .unwrap();
    assert_eq!(count, 1);
    assert_eq!(
        seen,
        Some(htt::Completion {
            id,
            status: Status::Ack,
            tid: None,
            ack_rssi: Some(37)
        })
    );
    assert_eq!(io.pending(), 0);
    s.with_device(|m, _| {
        let plane = m.data();
        assert_eq!(plane.descriptors, 70);
        assert_eq!(plane.aggregation, Some((64, 3)));
        assert_eq!(plane.entries, 128);
        assert_eq!(plane.bank.0 >> 32, 7);
        assert_eq!(m.transfers().last().unwrap().fragments, 2);
        let transfer = &plane.sent[0];
        assert_eq!(
            (
                transfer.id,
                transfer.vdev,
                transfer.tid,
                transfer.checksum,
                transfer.mode
            ),
            (id, 2, 6, true, 2)
        );
        assert_eq!(
            transfer.packet,
            [first.as_slice(), last.as_slice()].concat()
        );
    });
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
    assert_clean(&s);
}

#[test]
fn short_prefetch_and_rejected_submission_release_id() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let (_buf, seg) = mapped(&s, &[42; 19]);
    let short = Segment::new(seg.addr, 19);
    assert_eq!(
        io.transmit(&mut c, &s, packet(&[short], 19)),
        Err(Error::Invalid(Invalid::Frame))
    );
    assert_eq!(io.pending(), 0);
    let item = [seg];
    let p = packet(&item, 19);
    s.with_device(|m, _| m.inject(Inject::Pause));
    let id = io.transmit(&mut c, &s, p).unwrap();
    assert_eq!(
        io.transmit(&mut c, &s, p),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(io.pending(), 1);
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.service(cx);
    });
    process(&s, &mut c, &mut io, |r| {
        let Report::Sent(v) = r else { panic!() };
        assert_eq!(v.id, id);
    })
    .unwrap();
    assert_eq!(io.pending(), 0);
    assert_clean(&s);
}

#[test]
fn batch_refunds_only_after_validation() {
    let mut cfg = SETTINGS;
    cfg.tx = 2;
    let (s, mut c, mut io) = data_world(cfg);
    s.with_device(|m, _| m.inject(Inject::NoTxStatus));
    let (_buf, seg) = mapped(&s, &[7; 60]);
    let map = [seg];
    let p = packet(&map, 60);
    assert_eq!(io.transmit(&mut c, &s, p), Ok(0));
    assert_eq!(io.transmit(&mut c, &s, p), Ok(1));
    assert_eq!(
        io.transmit(&mut c, &s, p),
        Err(Error::Invalid(Invalid::Busy))
    );
    for bad in [0u8, 2, 255] {
        let b = [7, 0, 2, 0, 0, 0, bad, 0];
        assert_eq!(
            io.process(&s, &b, |_| panic!()),
            Err(Error::Device(Fault::Tag(u16::from(bad))))
        );
        assert_eq!(io.pending(), 2);
    }
    let mut values = vec![];
    let ids = [7, 0x32, 2, 0, 1, 0, 0, 0];
    assert_eq!(
        io.process(&s, &ids, |r| {
            let Report::Sent(v) = r else { panic!() };
            assert_eq!(v.status, Status::NoAck);
            assert_eq!(v.tid, Some(6));
            values.push(v.id);
        }),
        Ok(2)
    );
    assert_eq!(values, [1, 0]);
    assert_eq!(io.pending(), 0);
    assert_eq!(
        io.process(&s, &ids, |_| panic!()),
        Err(Error::Device(Fault::Tag(1)))
    );
    assert_clean(&s);
}

#[test]
fn more_than_one_tag_group_is_reclaimed_after_isolation() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    s.with_device(|m, _| m.inject(Inject::NoTxStatus));
    let (_buf, seg) = mapped(&s, &[0x11; 60]);
    for n in 0..70 {
        assert_eq!(io.transmit(&mut c, &s, packet(&[seg], 60)), Ok(n));
    }
    assert_eq!(io.pending(), 70);
    c.quiesce(&s).unwrap();
    assert_clean(&s);
    s.with_device(|m, _| m.reset());
    c.after_reset(&s);
    let mut ids = vec![];
    io.after_reset(|id| ids.push(id));
    assert!(ids.into_iter().eq(0..70));
    assert!(!io.active());
    assert_eq!(io.pending(), 0);
    bring_up(&s, &mut c);
    assert_eq!(
        s.run(c.start_htt(&s, &mut io, &mut [0; FRAME], |_| Ok(())))
            .unwrap()
            .major,
        3
    );
    assert_clean(&s);
}

#[test]
fn firmware_reorders_arbitrary_buffers() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let frames = [
        Reception::ethernet(&[1; 60]),
        Reception::ethernet(&[2; 38]),
        Reception::ethernet(&[3; 51]),
    ];
    let mut seen = vec![];
    for engine in [Engine::Data, Engine::Data2, Engine::Data3, Engine::Data] {
        assert!(s.with_device(|m, cx| m.receive(cx, engine, Delivery::Ordered, &frames, true)));
        let count = process(&s, &mut c, &mut io, |r| {
            let Report::Received(p) = r else { panic!("RX") };
            let info = p.info();
            assert_eq!(info.format, Format::Ethernet);
            assert_eq!((info.vdev, info.peer, info.tid), (Some(2), 33, 6));
            assert_eq!(
                (info.rssi, info.timestamp, info.sequence),
                (Some(29), Some(0xabba_beef), Some(9))
            );
            assert!(info.checksum);
            let mut buf = [0; 128];
            let data = p.copy(&mut buf).unwrap();
            let mut out = [0; 128];
            let n = info.ethernet(data, &mut out).unwrap();
            assert_eq!(data, &out[..n]);
            seen.push(data[0]);
        })
        .unwrap();
        assert_eq!(count, 3);
    }
    assert_eq!(seen, [3, 2, 1].repeat(4));
    assert_eq!(io.tail(), 20);
    assert_clean(&s);
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
}

#[test]
fn compact_offload_converts_llc_to_ethernet() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let mut bytes = [0; 40];
    bytes[0] = 8;
    bytes[4..10].fill(1);
    bytes[10..16].fill(2);
    bytes[24..32].copy_from_slice(&wlan::frame::snap(0x0800));
    bytes[32..].fill(9);
    assert!(s.with_device(|m, cx| m.receive(
        cx,
        Engine::Data,
        Delivery::Offload,
        &[Reception::ethernet(&bytes)],
        false
    )));
    process(&s, &mut c, &mut io, |r| {
        let Report::Received(p) = r else { panic!() };
        let info = p.info();
        assert!(info.offloaded);
        assert_eq!(info.format, Format::Native);
        let mut buf = [0; 50];
        let mut out = [0; 50];
        let n = info.ethernet(p.copy(&mut buf).unwrap(), &mut out).unwrap();
        assert_eq!(n, 22);
        assert_eq!(&out[..6], &[1; 6]);
        assert_eq!(&out[6..12], &[2; 6]);
        assert_eq!(&out[12..14], &[8, 0]);
        assert_eq!(&out[14..n], &[9; 8]);
    })
    .unwrap();
    assert_clean(&s);
}

#[test]
fn host_reorder_chain_wraps_at_last_slot() {
    let mut cfg = SETTINGS;
    cfg.rx.fill = 3;
    cfg.rx.reorder = Reorder::Host;
    let (s, mut c, mut io) = data_world(cfg);
    let bytes = vec![0x45; 3500];
    let msg = [Reception::ethernet(&bytes)];
    for _ in 0..3 {
        assert!(s.with_device(|m, cx| m.receive(
            cx,
            Engine::Data,
            Delivery::Sequential,
            &msg,
            false
        )));
        process(&s, &mut c, &mut io, |r| {
            let Report::Received(p) = r else { panic!() };
            assert_eq!(p.info().chained, 1);
            assert_eq!(p.segments()[0].len, 1688);
            assert_eq!(p.segments()[1].len, 1812);
            let mut buf = vec![0; 3500];
            assert_eq!(p.copy(&mut buf).unwrap(), &bytes[..]);
        })
        .unwrap();
    }
    assert_eq!(io.tail(), 9);
    assert_clean(&s);
}

#[test]
fn aggregate_tail_errors_suppress_every_payload() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let mut frames = [Reception::ethernet(&[0xab; 25]); 2];
    frames[0].last = false;
    frames[1].first = false;
    frames[1].status = Attention::DECRYPT_ERR;
    assert!(s.with_device(|m, cx| m.receive(cx, Engine::Data, Delivery::Ordered, &frames, false)));
    let n = process(&s, &mut c, &mut io, |r| {
        let Report::Received(p) = r else { panic!() };
        assert!(p.info().attention.failed());
        assert_eq!(p.segments(), []);
        let flags = p.info().attention.0;
        assert_eq!(
            p.copy(&mut [0; 48]),
            Err(Error::Device(Fault::Packet(Flaw::Damaged(flags))))
        );
    })
    .unwrap();
    assert_eq!(n, 2);
    assert_clean(&s);
}

#[test]
fn bad_descriptor_blocks_ownership_until_reset() {
    for fault in [Inject::NoDone, Inject::RxAddress] {
        let (s, mut c, mut io) = data_world(SETTINGS);
        let packets = [Reception::ethernet(&[1; 100])];
        s.with_device(|m, cx| {
            m.inject(fault);
            assert!(m.receive(cx, Engine::Data, Delivery::Ordered, &packets, false));
        });
        let error = process(&s, &mut c, &mut io, |_| panic!()).unwrap_err();
        assert!(matches!(
            error,
            Error::Device(Fault::Incomplete | Fault::Address(_))
        ));
        assert!(!io.active());
        assert_eq!(io.tail(), 8);
        assert_clean(&s);
    }
}

#[test]
fn duplicate_receive_address_is_rejected_before_callbacks() {
    let (s, _, mut io) = data_world(SETTINGS);
    let first = s.with_device(|m, cx| cx.read_u64_le(m.data().ring));
    let mut b = [0; 32];
    b[0] = 0x12;
    b[6] = 2;
    for at in [8, 20] {
        b[at..at + 8].copy_from_slice(&first.to_le_bytes());
    }
    assert_eq!(
        io.process(&s, &b, |_| panic!()),
        Err(Error::Device(Fault::Address(first)))
    );
    assert_eq!(io.tail(), 8);
    assert!(!io.active());
}

#[test]
fn version_rejection_and_timeout() {
    for fault in [Inject::Version(4), Inject::NoVersion] {
        let (s, mut c) = world_with(firmware(), &config());
        bring_up(&s, &mut c);
        let mut io = data(&s, SETTINGS);
        s.with_device(|m, _| m.inject(fault));
        let result = s.run(c.start_htt(&s, &mut io, &mut [0; FRAME], |_| Ok(())));
        match fault {
            Inject::NoVersion => assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Version,
                    ..
                })
            )),
            _ => assert_eq!(result, Err(Error::Unsupported(Unsupported::Version))),
        }
        assert_eq!(c.state(), State::Failed);
        assert!(!io.active());
    }
}

#[test]
fn completion_rssi_skips_retry_and_timestamp_words() {
    let packet = [7, 0, 1, 11, 5, 0, 255, 255, 5, 0, 0, 0, 0, 0, 0, 0, 63, 0];
    let Event::Tx(v) = Event::parse(&packet).unwrap() else {
        panic!()
    };
    let done = v.records().next().unwrap();
    assert_eq!((done.id, done.ack_rssi), (5, Some(63)));
    assert!(Event::parse(&packet[..17]).is_err());
}

#[test]
fn memory_dimensions_and_frame_validation() {
    assert_eq!(
        htt::wire::bank(BusAddr(0), 1),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert!(htt::wire::ring(BusAddr(64), BusAddr(4096), 128, 128).is_err());
    let frags = [Segment::new(BusAddr(0), 32); 7];
    let f = packet(&frags, 224);
    assert_eq!(
        f.encode(0, BusAddr(512)),
        Err(Error::Invalid(Invalid::Frame))
    );
    assert!(
        htt::Aggregation {
            ampdu: 65,
            amsdu: 3
        }
        .command()
        .is_err()
    );
}
#[test]
fn rx_status_and_radiotap_in_raw_mode() {
    use wlan::{Band, Channel, Width, radiotap};
    let (s, mut c, mut io) = data_world(SETTINGS);
    let channel = Channel::new(Band::Ghz5, 36).unwrap();
    let mut stream = htt::radio::Stream::LINUX;
    let mut frame = [0; 32];
    frame[0] = 8;
    frame[28..].copy_from_slice(&[0x44, 0x33, 0x22, 0x11]);
    for status in [Attention::NONE, Attention::FCS_ERR] {
        let packet = Reception {
            packet: &frame,
            format: Format::Raw,
            status,
            first: true,
            last: true,
            seal: None,
        };
        s.with_device(|m, cx| {
            m.signal([12 << 24, 1 << 10 | 2, 7 << 4 | 1]);
            assert!(m.receive(cx, Engine::Data, Delivery::Ordered, &[packet], false));
        });
        let count = process(&s, &mut c, &mut io, |report| {
            let Report::Received(rx) = report else {
                panic!()
            };
            let signal = rx.signal().unwrap().unwrap();
            assert_eq!(signal.chains, [Some(28), Some(22), None, None]);
            let status = stream.observe(&rx, channel).unwrap().unwrap();
            assert_eq!(status.signal, Some(-66));
            let rate = status.rate.unwrap();
            assert_eq!(
                (rate.encoding, rate.mcs, rate.streams),
                (radiotap::Encoding::Vht, Some(7), Some(2))
            );
            assert_eq!((rate.width, rate.guard_ns), (Some(Width::Mhz80), Some(400)));
            let mut out = [0xfd; 128];
            if rx.info().attention.failed() {
                assert!(status.corrupt());
                assert!(rx.radiotap(status, &mut out).is_err());
                assert_eq!(out, [0xfd; 128]);
            } else {
                let n = rx.radiotap(status, &mut out).unwrap();
                let record = radiotap::Packet::parse(&out[..n]).unwrap();
                assert_eq!(record.status, status);
                assert_eq!(record.fcs, Some(0x1122_3344));
                assert_eq!(record.frame.header(), &frame[..24]);
                assert_eq!(record.status.ampdu.unwrap().flags, 12);
            }
        });
        assert_eq!(count.unwrap(), 1);
    }
    assert_clean(&s);
}

#[test]
fn legacy_ht_and_mu_vht_signal_decoding() {
    use htt::radio::Signal;
    let mut b = [0; 40];
    b[16] = 128;
    b[23] = 4;
    for (code, rate) in [
        (11, Some(12)),
        (0x13, Some(2)),
        (0x15, Some(11)),
        (0x17, None),
    ] {
        b[20] = code;
        let sig = Signal::decode(&b, 0).unwrap();
        assert_eq!(sig.legacy, rate);
        assert_eq!(sig.combined, None);
        assert_eq!(sig.short, code == 0x15);
    }
    b[23] = 9;
    b[24] = 15 | 128;
    let rate = Signal::decode(&b, 0).unwrap().rate.unwrap();
    assert_eq!((rate.mcs, rate.streams), (Some(15), Some(2)));
    b[23] = 12;
    b[24] = 16;
    let rate = Signal::decode(&b, 0).unwrap().rate.unwrap();
    assert_eq!((rate.mcs, rate.streams), (None, None));
    assert!(Signal::decode(&b, usize::MAX).is_err());
}
#[test]
fn completion_retry_chain_timestamps_signal_and_phy_extensions() {
    let mut b = vec![7, 0, 2, 0x3b, 1, 0, 2, 0, 2, 0, 9, 1, 1, 0, 8, 0];
    for word in [
        5u32,
        6,
        0x0020_001e,
        100,
        1,
        200,
        2,
        501,
        0x04f8_00c0,
        0x1234_5678,
        502,
        0,
        0,
    ] {
        b.extend_from_slice(&word.to_le_bytes());
    }
    let Event::Tx(batch) = Event::parse(&b).unwrap() else {
        panic!()
    };
    assert!(batch.retries().eq([(2, 9), (1, 8)]));
    let mut details = batch.details();
    let first = details.next().unwrap();
    assert_eq!(first.completion.ack_rssi, Some(30));
    assert_eq!((first.time, first.tsf), (Some(5), Some(1 << 32 | 0x64)));
    let header = first.header.unwrap();
    assert_eq!(
        (header.timestamp, header.retries(), header.legacy()),
        (501, 1, Some(12))
    );
    assert_eq!((header.control, header.sequence), (0x5678, 0x1234));
    let second = details.next().unwrap();
    assert_eq!(second.completion.ack_rssi, Some(32));
    assert_eq!(
        (second.time, second.tsf),
        (Some(6), Some(2u64 << 32 | 0xc8))
    );
    for n in 0..b.len() {
        assert!(Event::parse(&b[..n]).is_err());
    }
}

#[test]
fn newer_completion_statuses_release_existing_ids() {
    use htt::completion::Completions;
    for (id, status) in [
        (4, Status::PeerDeleted),
        (5, Status::Drop),
        (6, Status::Inspect),
    ] {
        let bytes = [7, id, 1, 0, 9, 0];
        let done = Completions::parse(&bytes)
            .unwrap()
            .records()
            .next()
            .unwrap();
        assert_eq!(done.status, status);
        assert_eq!(done.id, 9);
    }
    assert!(Completions::parse(&[7, 7, 1, 0, 9, 0]).is_err());
    assert!(Completions::parse(&[7, 0, 0, 0]).is_err());
    assert!(Completions::parse(&[7, 0, 1, 1, 9, 0, 0, 0, 1, 0, 2, 1]).is_err());
}
