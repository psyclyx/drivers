//! Counter pages, diagnostic streams and HTC packet-log control.
use super::{Error, Invalid, Kind, Owner, PEER, Peer, R, common};
use ath10k::{
    Config, Rx,
    htt::Format,
    wmi::{
        Event,
        diag::{Filter, Layout, Packet, PacketLog, Topic},
        stats::{Mask, PeerQuery, Query, Table},
    },
};
use eth::MacAddr;
use hw::ByteSource;
use proptest::prelude::*;
use qca_fw::wmi::Writer;

impl Owner {
    pub(super) fn report(&mut self) -> Event<'_> {
        let bytes = self
            .mlme
            .poll(&mut self.c, &self.s, &mut self.memory.rx)
            .unwrap();
        let Some(Rx::Wmi(m)) = bytes else {
            panic!("expected WMI report")
        };
        Event::parse(m).unwrap()
    }
}

#[test]
fn exact_radio_interface_and_extended_records() {
    let mut owner = Owner::station();
    let mask = Mask::RADIO
        | Mask::INTERFACE
        | Mask::MIB
        | Mask::MIB_EXTENDED
        | Mask::PEER
        | Mask::EXTENDED
        | Mask::BEACON
        | Mask::FILTER;
    owner.command(R::Statistics(Query {
        mask,
        vdev: 1,
        radio: 2,
        peer: None,
    }));
    let Event::Statistics(stats) = owner.report() else {
        panic!()
    };
    assert_eq!(stats.last(), Some(true));
    assert_eq!(stats.radio_id(), Some(2));
    assert_eq!(stats.mask(), mask);
    let r = stats.radios().next().unwrap();
    assert_eq!((r.noise, r.busy, r.cycles), (-97, 33, 100));
    assert_eq!((r.tx[22], r.rx[13]), (23, 37));
    let iface = stats.interfaces().next().unwrap();
    assert_eq!((iface.vdev, iface.rates[0], iface.beacons[9]), (1, 21, 40));
    let peer = stats.peers().next().unwrap();
    assert_eq!((peer.address, peer.rssi, peer.rx), (PEER.mac, -64, 54000));
    let extended = stats.extended().next().unwrap();
    assert_eq!(
        (extended.address, extended.duration, extended.multicast),
        (PEER.mac, 16u64 << 32 | 9, 3)
    );
    for (table, n) in [
        (Table::Mib, 156),
        (Table::MibExtended, 60),
        (Table::Beacon, 12),
        (Table::Filter, 24),
    ] {
        assert_eq!(stats.records(table).next().unwrap().len(), n);
    }
    assert_eq!(stats.records(Table::Channel).len(), 0);
}

#[test]
fn peer_pages_partition_rate_histograms() {
    let mut t = Owner::station();
    for i in 0..8 {
        let mac = MacAddr([2, 1, 2, 3, 8, i]);
        t.command(R::Add(Peer { vdev: 1, mac }, Kind::Default));
    }
    t.command(R::PeerActivity(PeerQuery {
        vdev: 1,
        peer: None,
        reset: false,
    }));
    let Event::PeerActivity(page) = t.report() else {
        panic!()
    };
    assert_eq!(page.vdev, 1);
    assert!(page.more);
    let mut records = page.records();
    let a = records.next().unwrap();
    assert_eq!(
        (a.bytes, a.packets),
        ([1 << 32 | 1024, 3 << 32 | 4096], [17, 19])
    );
    assert_eq!(a.kbps, [6000, 54000]);
    assert_eq!((a.rssi, a.chains[0]), (-50, -47));
    assert!(a.tx_rates().eq([1]));
    assert!(a.rx_rates().eq([15]));
    assert!(records.next().unwrap().tx_rates().eq([2, 3]));
    assert_eq!(records.count(), 6);
    let Event::PeerActivity(page) = t.report() else {
        panic!()
    };
    assert!(!page.more);
    assert_eq!(page.records().next().unwrap().address, PEER.mac);
    t.command(R::PeerActivity(PeerQuery {
        vdev: 1,
        peer: Some(PEER.mac),
        reset: true,
    }));
    let Event::PeerActivity(page) = t.report() else {
        panic!()
    };
    assert_eq!(page.records().count(), 1);
}

fn event(id: u32, write: impl FnOnce(&mut Writer<'_>)) -> Vec<u8> {
    let mut out = vec![0u8; 2048];
    let mut w = Writer::command(&mut out, id).unwrap();
    write(&mut w);
    let len = w.finish();
    out.truncate(len);
    out
}

#[test]
fn missing_bytes_are_never_submitted_to_callers() {
    for count in [2, u32::MAX, 1 << 30] {
        let frame = event(0x1d004, |w| {
            w.words(70, &[1, 0, 0, count, 0, 0, 0]).unwrap();
            w.words(17, &[0; 5]).unwrap();
        });
        assert!(Event::parse(&frame).is_err());
    }
    let legacy = event(0x1d004, |w| {
        w.words(70, &[1, 0, 0, 1, 0, 0, 0]).unwrap();
        w.words(17, &[0; 5]).unwrap();
    });
    let Event::Statistics(s) = Event::parse(&legacy).unwrap() else {
        panic!()
    };
    assert_eq!(s.radio_id(), None);
    assert_eq!(s.last(), None);
    assert_eq!(s.peers().count(), 1);
    // What comes after the records of the counts is not one of them.
    let longer = event(0x1d004, |w| {
        w.words(70, &[1, 0, 0, 1, 0, 0, 0]).unwrap();
        w.words(17, &[1, 2, 3, 4, 5, 6, 7]).unwrap();
    });
    let Event::Statistics(s) = Event::parse(&longer).unwrap() else {
        panic!()
    };
    assert_eq!(s.peers().map(|p| p.rx).collect::<Vec<_>>(), [5]);
    assert_eq!(s.extended().count(), 0);
    for (records, tag, words, n) in [
        (1, 603, 26, 0),
        (0, 603, 26, 0),
        (1, 604, 26, 0),
        (1, 603, 25, 0),
        (1, 603, 27, 0),
        (1, 603, 28, 1),
        (1, 603, 28, u32::MAX),
    ] {
        let frame = event(0x1600b, |w| {
            w.words(604, &[1, records, 0]).unwrap();
            let mut body = Writer::array(w.reserve(18, 4 + 4 * words).unwrap());
            let mut counters = [0; 28];
            counters[26] = n;
            body.words(tag, &counters[..words]).unwrap();
        });
        assert_eq!(
            Event::parse(&frame).is_ok(),
            records == 1 && tag == 603 && words == 26
        );
    }
}

#[test]
fn diagnostic_capabilities_and_wire_subscription() {
    let frame = event(0x16006, |w| {
        w.words(418, &[2]).unwrap();
        w.words(16, &[0x62468, 0x15321]).unwrap();
    });
    let Event::Topics(topics) = Event::parse(&frame).unwrap() else {
        panic!()
    };
    let mut records = topics.records();
    let a = records.next().unwrap();
    assert!(a.frequent && a.extended);
    assert_eq!(
        a.topic,
        Topic {
            id: 0x2468,
            log: false
        }
    );
    let b = records.next().unwrap();
    assert!(b.topic.log);
    let mut t = Owner::new();
    t.command(R::Subscribe(&[(a.topic, true), (b.topic, true)]));
    t.command(R::Subscribe(&[(a.topic, false)]));
    t.s.with_device(|m, _| assert!(m.radio().subscriptions.iter().copied().eq([0x15321])));
}

#[test]
fn container_honors_item_padding_and_validates_the_last_record() {
    let make = |count, n: u32| {
        event(0x1d00d, |w| {
            w.words(260, &[count]).unwrap();
            w.words(
                17,
                &[0x30001, 1234, 7, 0xddaa_bbcc, n << 16 | 2, 912, 11, 0x1234],
            )
            .unwrap();
        })
    };
    let frame = make(2, 2);
    let Event::Diagnostics(batch) = Event::parse(&frame).unwrap() else {
        panic!()
    };
    let mut entries = batch.records();
    let a = entries.next().unwrap();
    assert_eq!((a.kind, a.timestamp, a.code), (1, 1234, 7));
    assert_eq!(a.payload, [0xcc, 0xbb, 0xaa]);
    assert_eq!(entries.next().unwrap().payload, [0x34, 0x12]);
    assert!(entries.next().is_none());
    for (count, n) in [(2, 5), (1, 2), (3, 2), (u32::MAX, 0xffff)] {
        assert!(Event::parse(&make(count, n)).is_err());
    }
    for (id, kind) in [(0x1d003, 0), (0x1d005, 1), (0x1d011, 2)] {
        let raw = event(id, |w| w.words(17, &[12, 34]).unwrap());
        let (data, k) = match Event::parse(&raw).unwrap() {
            Event::Debug(b) => (b, 0),
            Event::Print(b) => (b, 1),
            Event::Diagnostic(b) => (b, 2),
            _ => panic!(),
        };
        assert_eq!((k, data.u32_at(4)), (kind, 34));
    }
}

#[test]
fn packet_log_requires_an_htc_endpoint_and_stops_at_disable() {
    let log = |filter| R::PacketLog(PacketLog { radio: 0, filter });
    assert_eq!(
        Owner::new().issue(log(Filter::PHY)),
        Err(Error::Invalid(Invalid::Route))
    );
    let cfg = Config {
        log: true,
        ..common::config()
    };
    let (s, mut c) = common::world_with(ath10k_model::ModelConfig::firmware(), &cfg);
    let mut fw = common::Fw::new(s.alloc(1024, 64), Format::Native);
    let mut plane = common::data(&s, common::SETTINGS);
    let mut memory = common::Scratch::new();
    s.run(c.start(&s, &mut fw, &mut plane, &mut memory.workspace(), |_| Ok(())))
        .unwrap();
    let mut owner = fw.management().unwrap();
    let raw = [3, 0, 4, 0, 2, 1, 3, 0, 5, 0, 0, 0, 6, 0, 0, 0, 7, 8, 9, 0];
    for filter in [Filter::TX | Filter::PHY, Filter::NONE] {
        s.run(owner.issue(&mut c, &s, log(filter), &mut memory.workspace(), |_| Ok(())))
            .unwrap();
        s.with_device(|m, cx| {
            m.packet_log(cx, 1, &raw);
            m.packet_log(cx, 2, &raw);
        });
        let mut received = 0;
        while let Some(msg) = owner.poll(&mut c, &s, &mut memory.rx).unwrap() {
            if let Rx::Log(bytes) = msg {
                let p = Packet::parse(bytes, Layout::Helium).unwrap();
                assert_eq!((p.flags, p.missed, p.kind, p.radio), (3, 4, 2, Some(1)));
                assert_eq!(
                    (p.timestamp, p.specific, p.payload),
                    (5, Some(6), &[7, 8, 9][..])
                );
                received += 1;
            }
        }
        assert_eq!(received, u32::from(!filter.is_empty()));
    }
    common::assert_clean(&s);
    assert_eq!(
        Packet::parse(&raw[..15], Layout::Legacy).unwrap().payload,
        [6, 0, 0]
    );
    assert!(Packet::parse(&raw, Layout::Legacy).is_err());
    assert!(Packet::parse(&raw[..15], Layout::Specific).is_err());
}

proptest! {
    #[test]
    fn legacy_packet_length_is_an_exact_prefix(len in any::<u16>(), n in 0usize..1024){
        let mut bytes=vec![0;12+n];
        bytes[6..8].copy_from_slice(&len.to_le_bytes());
        let result=Packet::parse(&bytes,Layout::Legacy);
        prop_assert_eq!(result.is_ok(),(usize::from(len)..=usize::from(len).next_multiple_of(4)).contains(&n));
    }
}
#[test]
fn spectral_selection_and_linux_fft_sample() {
    use ath10k::wmi::spectral::{Config, Operation, Reason, Report, Stage};
    let mut t = Owner::station();
    let tsf = 0x0102_0304_0506_0708;
    assert!(t.issue(R::Spectral(1, Operation::Trigger)).is_err());
    for bins in [64u16, 128, 256] {
        let cfg = Config {
            bins,
            chains: 3,
            ..Config::LINUX
        };
        for op in cfg.sequence() {
            t.command(R::Spectral(1, op));
        }
        assert_eq!(t.mlme.spectral(), Some((1, Stage::Triggered)));
        assert_eq!(
            t.suspend(super::Sleep::Wireless),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(
            t.issue(R::Restart(super::start())),
            Err(Error::Invalid(Invalid::State))
        );
        t.poll().unwrap();
        t.s.with_device(|m, cx| m.measurement(cx, tsf));
        let Event::Phy(batch) = t.report() else {
            panic!()
        };
        assert_eq!(batch.tsf, tsf);
        let sample = batch.records().next().unwrap();
        assert_eq!(sample.reason, Reason::Spectral);
        assert_eq!(sample.centers, [5180, 0]);
        assert_eq!(sample.noise, [-95, -96, -93, -94]);
        let Report::Fft(fft) = sample.reports().next().unwrap() else {
            panic!()
        };
        assert_eq!(fft.bins.len(), usize::from(bins));
        assert_eq!((fft.gain, fft.base, fft.peak, fft.chain), (19, 27, -2, 1));
        assert_eq!((fft.magnitude, fft.exponent()), (380, Some(2)));
        let mut out = [0; 285];
        assert_eq!(
            fft.sample(&sample, tsf, &mut out[..92]),
            Err(Error::Invalid(Invalid::Space))
        );
        let n = fft.sample(&sample, tsf, &mut out).unwrap();
        assert_eq!(n, 29 + usize::from(bins));
        assert_eq!(out[0], 3);
        assert_eq!(&out[1..3], &(bins + 26).to_be_bytes());
        assert_eq!(out[3], 22);
        assert_eq!(&out[16..24], &tsf.to_be_bytes());
        assert_eq!(out[24], 254);
        let mid = usize::from(bins / 2);
        assert_eq!(out[29 + mid], 204);
        assert_eq!(fft.bins[mid], 0);
        t.command(R::Spectral(1, Operation::Disable));
    }
    assert_eq!(t.mlme.spectral(), None);
    let bad = Config {
        chains: 4,
        ..Config::LINUX
    };
    assert_eq!(
        t.issue(R::Spectral(1, Operation::Configure(bad))),
        Err(Error::Invalid(Invalid::Parameter))
    );
    t.suspend(super::Sleep::Wireless).unwrap();
}

#[test]
fn nested_phy_reports_reject_malformed_second_event() {
    let make = |n, body, tail| {
        event(0x4003, |w| {
            let mut words = [0; 23];
            words[2] = 0x05_1412;
            words[9] = 12;
            words[10] = 0xbbf8_0008;
            words[11] = 222;
            words[12] = 333;
            words[15] = 0x24_2823;
            words[22] = tail;
            w.words(39, &[n, 1, 0, body, 1, 2, 3, 4]).unwrap();
            w.words(17, &words).unwrap();
        })
    };
    for (count, bytes, tail) in [
        (1, 92, 0),
        (2, 91, 0),
        (2, u32::MAX, 0),
        (2, 92, u32::MAX),
        (u32::MAX, 92, 0),
    ] {
        assert!(Event::parse(&make(count, bytes, tail)).is_err());
    }
    let frame = make(2, 92, 0);
    let Event::Phy(batch) = Event::parse(&frame).unwrap() else {
        panic!()
    };
    assert_eq!(batch.masks, Some([2, 3, 4]));
    let mut records = batch.records();
    let first = records.next().unwrap();
    assert_eq!(
        first.reports().next(),
        Some(ath10k::wmi::spectral::Report::Pulse([222, 333]))
    );
    assert_eq!(records.next().unwrap().width, 40);
    let dfs = event(0x4006, |w| {
        w.words(232, &[500, 1, 200, 3, 5_260_000, 20, 5260, 0x0143_4601])
            .unwrap();
    });
    let Event::Dfs(pulse) = Event::parse(&dfs).unwrap() else {
        panic!()
    };
    assert_eq!(pulse.centers, [5260, 0]);
    assert_eq!(pulse.rssi, [70, 67]);
    assert_eq!(pulse.peak, None);
}
#[test]
fn passive_vdev_uses_radio_address_without_peer_or_tx() {
    use super::{Interface, Role, STA, Start, Up, channel};
    let mut t = Owner::station();
    let observer = Interface {
        id: 2,
        role: Role::Monitor,
        mac: STA.mac,
    };
    t.command(R::Create(observer));
    assert!(t.issue(R::Create(Interface { id: 3, ..observer })).is_err());
    assert!(
        t.issue(R::Add(
            Peer {
                vdev: 2,
                mac: PEER.mac
            },
            Kind::Default
        ))
        .is_err()
    );
    let cfg = Start::monitor(2, channel());
    t.command(R::Start(cfg));
    assert!(
        t.issue(R::Up(Up {
            vdev: 2,
            aid: 1,
            bssid: STA.mac
        }))
        .is_err()
    );
    t.command(R::Up(Up {
        vdev: 2,
        aid: 0,
        bssid: STA.mac,
    }));
    assert!(t.mlme.tx_enabled(1));
    assert!(!t.mlme.tx_enabled(2));
    t.s.with_device(|m, _| assert_eq!(m.radio().ports[&2].role, [4, 0]));
    t.command(R::Down(2));
    t.command(R::Stop(2));
    t.command(R::Delete(2));
    assert!(t.mlme.port(2).is_none());
}
#[test]
fn beacons_missed_in_a_row() {
    let mut t = Owner::station();
    for (words, silent) in [
        ([0, 0, 0, 0, 0, 0, 0, 0, 0, 0], 0),
        ([9, 0, 0, 0, 0, 0, 0, 0, 0, 0], 0),
        // One came, and the two after it did not.
        ([9, 3, 0b1011, 0, 0, 0, 0, 0, 0, 0], 2),
        ([200, 36, u32::MAX, 0b10111, 0, 0, 0, 0, 0, 0], 35),
        // Bits of beacons that never were mean nothing.
        ([5, 5, u32::MAX, u32::MAX, 0, 0, 0, 0, 0, 0], 5),
        ([255, 255, !0, !0, !0, !0, !0, !0, !0, !0], 255),
    ] {
        t.s.with_device(|m, _| m.set_reception(words));
        t.command(R::Reception(1));
        let Event::Reception(r) = t.report() else {
            panic!()
        };
        assert_eq!((r.vdev, r.beacons, r.missed), (1, words[0], words[1]));
        assert_eq!((&r.history[..], r.silent()), (&words[2..], silent));
    }
    assert_eq!(
        t.issue(R::Reception(0)),
        Err(Error::Invalid(Invalid::State))
    );
    // An event that is too short is no answer.
    t.event(0x500b, 773, &[1; 10]);
    assert!(t.poll().is_err());
}
