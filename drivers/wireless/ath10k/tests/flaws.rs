//! Every receive check by itself: its own reason and values, and what
//! becomes of the ring.
mod common;
use ath10k::{
    Engine, Error, Fault, Flaw, Profile, Rx,
    htt::{Attention, Dropped, Info, Reorder, Report, radio::Signal},
    target::FRAME,
    wmi::{self, Event},
};
use ath10k_model::{Delivery, Reception};
use common::*;
use hw::{BusAddr, ByteSource};
use qca_fw::wmi::Writer;
use std::{collections::BTreeSet, vec::Vec};

/// Offsets in the receive descriptor.
const ATTENTION: u64 = 4;
const CHAINED: u64 = 10;
const LENGTH: u64 = 28;
const END: u64 = 64;
const FIRST: u32 = 1 << 14;
const LAST: u32 = 1 << 15;
/// Bytes for a payload in one slot.
const ROOM: u16 = 1688;

fn message(s: &S, c: &mut C) -> Vec<u8> {
    let mut rx = [0; FRAME];
    let Some(Rx::Htt(body)) = c.poll(s, &mut rx).unwrap() else {
        panic!("missing HTT event")
    };
    body.to_vec()
}
/// Where the buffer of one record is.
fn slot(list: &[u8], i: usize) -> BusAddr {
    BusAddr(list.u64_at(8 + 12 * i))
}
fn poke(s: &S, at: BusAddr, bytes: &[u8]) {
    s.with_device(|_, cx| cx.write(at, bytes));
}
fn boundary(s: &S, at: BusAddr, flags: u32) {
    poke(s, at.offset(END), &flags.to_le_bytes());
}
const fn fault(flaw: Flaw) -> Error {
    Error::Device(Fault::Packet(flaw))
}

/// Five MSDUs in a list. `spoil` damages the ones in the middle. What was
/// delivered by the first byte, and what was dropped.
fn list(
    s: &S,
    c: &mut C,
    io: &mut Plane,
    kind: Delivery,
    spoil: impl FnOnce(&S, &mut Vec<u8>),
) -> (Vec<u8>, Vec<Dropped>) {
    let bytes: [[u8; 60]; 5] = core::array::from_fn(|i| [i as u8 + 1; 60]);
    let packets = bytes.each_ref().map(|b| Reception::ethernet(b));
    assert!(s.with_device(|m, cx| m.receive(cx, Engine::Data, kind, &packets, false)));
    let mut body = message(s, c);
    spoil(s, &mut body);
    let (mut came, mut dropped) = (Vec::new(), Vec::new());
    let tail = io.tail();
    let n = io.process(s, &body, |report| match report {
        Report::Received(p) => {
            let mut room = [0; 60];
            came.push(p.copy(&mut room).unwrap()[0]);
        }
        Report::Dropped(d) => dropped.push(d),
        _ => panic!("neither"),
    });
    assert_eq!(n, Ok(5));
    // Every buffer is back, and the ring goes on.
    assert!(io.active());
    assert_eq!(io.tail(), (tail + 5) % 128);
    assert_clean(s);
    (came, dropped)
}
type Spoil = fn(&S, &mut Vec<u8>);
const fn dropped(flaw: Flaw, msdus: u16) -> Dropped {
    Dropped { flaw, msdus }
}

#[test]
fn only_the_bad_aggregate_of_a_list_is_dropped() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let cases: [(Spoil, &[u8], Dropped); 8] = [
        (
            |s, b| poke(s, slot(b, 2).offset(CHAINED), &[3]),
            &[1, 2, 4, 5],
            dropped(Flaw::Chained(3), 1),
        ),
        (
            |_, b| b[8 + 24 + 8..][..2].fill(0),
            &[1, 2, 4, 5],
            dropped(Flaw::Empty(1 << 31 | 3), 1),
        ),
        (
            |_, b| b[8 + 24 + 8..][..2].copy_from_slice(&(ROOM + 1).to_le_bytes()),
            &[1, 2, 4, 5],
            dropped(Flaw::Long(ROOM + 1, ROOM), 1),
        ),
        // The length is wrong in the last of three, so none of them goes on.
        (
            |s, b| {
                boundary(s, slot(b, 1), FIRST);
                boundary(s, slot(b, 2), 0);
                boundary(s, slot(b, 3), LAST);
                b[8 + 36 + 8..][..2].fill(0xff);
            },
            &[1, 5],
            dropped(Flaw::Long(u16::MAX, ROOM), 3),
        ),
        (
            |s, b| boundary(s, slot(b, 2), LAST),
            &[1, 2, 4, 5],
            dropped(Flaw::Headless(1 << 31 | 3), 1),
        ),
        (
            |s, b| {
                boundary(s, slot(b, 0), 0);
                boundary(s, slot(b, 1), LAST);
            },
            &[3, 4, 5],
            dropped(Flaw::Headless(1 << 31 | 3), 2),
        ),
        (
            |s, b| {
                boundary(s, slot(b, 1), FIRST);
                boundary(s, slot(b, 2), 0);
            },
            &[1, 4, 5],
            dropped(Flaw::Reopened(2), 2),
        ),
        (
            |s, b| {
                boundary(s, slot(b, 3), FIRST);
                boundary(s, slot(b, 4), 0);
            },
            &[1, 2, 3],
            dropped(Flaw::Unended(2), 2),
        ),
    ];
    for (spoil, came, why) in cases {
        let got = list(&s, &mut c, &mut io, Delivery::Ordered, spoil);
        assert_eq!(got, (came.to_vec(), vec![why]));
        // Nothing of it stays for the next list.
        let got = list(&s, &mut c, &mut io, Delivery::Ordered, |_, _| {});
        assert_eq!(got, (vec![1, 2, 3, 4, 5], vec![]));
    }
}

#[test]
fn a_compact_header_cannot_claim_more_than_its_slot() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    for len in [2042u16, u16::MAX] {
        let got = list(&s, &mut c, &mut io, Delivery::Offload, |s, b| {
            poke(s, slot(b, 1), &len.to_le_bytes());
        });
        let why = dropped(Flaw::Long(len, 2041), 1);
        assert_eq!(got, (vec![1, 3, 4, 5], vec![why]));
    }
}

/// Before, the length of a damaged MSDU could end everything.
#[test]
fn a_damaged_msdu_says_so_whatever_its_length() {
    let (s, mut c, mut io) = data_world(SETTINGS);
    let bad = Reception {
        status: Attention::FCS_ERR,
        ..Reception::ethernet(&[7; 60])
    };
    for len in [0, ROOM + 1, u16::MAX] {
        assert!(s.with_device(|m, cx| m.receive(
            cx,
            Engine::Data,
            Delivery::Ordered,
            &[bad],
            false
        )));
        let mut body = message(&s, &mut c);
        body[16..18].copy_from_slice(&len.to_le_bytes());
        let n = io.process(&s, &body, |report| {
            let Report::Received(p) = report else {
                panic!("not delivered")
            };
            let flags = p.info().attention;
            assert!(flags.contains(Attention::FCS_ERR));
            assert_eq!((p.info().len, p.segments()), (0, &[][..]));
            assert_eq!(p.copy(&mut [0; 60]), Err(fault(Flaw::Damaged(flags.0))));
        });
        assert_eq!(n, Ok(1));
        assert!(io.active());
    }
}

#[test]
fn the_wrong_kind_of_list_stops_the_ring() {
    let mut host = SETTINGS;
    host.rx.reorder = Reorder::Host;
    let mut counted = [0; 52];
    counted[0] = 1;
    counted[7] = 1;
    let mut crowded = [0; 8 + 12 * 9];
    crowded[0] = 0x12;
    crowded[6] = 9;
    for (cfg, body, flaw) in [
        (SETTINGS, &counted[..], Flaw::Sequential),
        (host, &crowded[..], Flaw::Ordered),
        (SETTINGS, &crowded[..], Flaw::Crowded(9, 8)),
    ] {
        let (s, _, mut io) = data_world(cfg);
        let result = io.process(&s, body, |_| panic!("delivered"));
        assert_eq!(result, Err(fault(flaw)));
        assert!(!io.active());
        assert_eq!(io.tail(), 8);
    }
}

type Poke = fn(&S, &[BusAddr]);
/// With counts instead of addresses nobody knows where the next MSDU is
/// once one is wrong, so all of these stop the ring.
#[test]
fn counted_msdus_have_a_reason_each() {
    let quiet: Poke = |_, _| {};
    let cases: [(u16, usize, Poke, Poke, Flaw); 8] = [
        (
            8,
            8,
            |s, all| {
                for at in all {
                    boundary(s, *at, 0);
                }
                boundary(s, all[0], FIRST);
            },
            quiet,
            Flaw::Endless(8),
        ),
        (
            8,
            1,
            |s, all| boundary(s, all[0], LAST),
            quiet,
            Flaw::Misplaced(0),
        ),
        (
            8,
            1,
            |s, all| poke(s, all[0].offset(CHAINED), &[8]),
            quiet,
            Flaw::Exhausted(9, 8),
        ),
        (
            16,
            1,
            |s, all| poke(s, all[0].offset(CHAINED), &[9]),
            quiet,
            Flaw::Parts(10),
        ),
        (
            8,
            1,
            |s, all| poke(s, all[0].offset(CHAINED), &[1]),
            quiet,
            Flaw::Unused(60, 2),
        ),
        (
            8,
            1,
            |s, all| poke(s, all[0].offset(LENGTH), &3000u32.to_le_bytes()),
            quiet,
            Flaw::Overlong(3000 - usize::from(ROOM)),
        ),
        // Between the first look and the second it has another size.
        (
            8,
            2,
            |s, all| {
                boundary(s, all[0], FIRST);
                boundary(s, all[1], LAST);
            },
            |s, all| poke(s, all[1].offset(CHAINED), &[1]),
            Flaw::Grown(2, 1),
        ),
        (
            8,
            2,
            |s, all| {
                boundary(s, all[0], FIRST);
                boundary(s, all[1], LAST);
                poke(s, all[1].offset(CHAINED), &[1]);
            },
            |s, all| poke(s, all[1].offset(CHAINED), &[0]),
            Flaw::Leftover(1),
        ),
    ];
    for (fill, count, before, during, flaw) in cases {
        let mut cfg = SETTINGS;
        (cfg.rx.reorder, cfg.rx.fill) = (Reorder::Host, fill);
        let (s, mut c, mut io) = data_world(cfg);
        let all: Vec<_> = (0..count)
            .map(|i| {
                s.with_device(|m, cx| BusAddr(cx.read_u64_le(m.data().ring.offset(8 * i as u64))))
            })
            .collect();
        let packets = vec![Reception::ethernet(&[1; 60]); count];
        assert!(s.with_device(|m, cx| m.receive(
            cx,
            Engine::Data,
            Delivery::Sequential,
            &packets,
            false
        )));
        before(&s, &all);
        let body = message(&s, &mut c);
        let result = io.process(&s, &body, |_| during(&s, &all));
        assert_eq!(result, Err(fault(flaw)));
        assert!(!io.active());
    }
}

#[test]
fn short_sections_and_refused_management_frames_say_how_much_there_was() {
    let mut words = [0u8; 552];
    words[usize::try_from(ATTENTION).unwrap() + 3] = 0x80;
    let got = Info::decode_for(Profile::ADRASTEA, &words[..], 1);
    assert_eq!(got, Err(fault(Flaw::Descriptor(551))));
    assert!(Info::decode_for(Profile::ADRASTEA, &words[..], 0).is_ok());
    assert_eq!(Info::offload(&words[..], 546), Err(fault(Flaw::Compact(6))));
    assert_eq!(
        Signal::decode(&words[..], 513),
        Err(fault(Flaw::Signal(39)))
    );
    let frame = wmi::mgmt::Received {
        channel: 13,
        snr: 1,
        rate: 0,
        mode: 0,
        status: 0x21,
        rssi: [0; 4],
        bytes: &[],
    };
    assert_eq!(frame.frame().unwrap_err(), fault(Flaw::Management(0x21)));
}

/// Whoever counts them needs a number for each.
#[test]
fn reasons_have_different_numbers() {
    let all = [
        Flaw::Chained(1),
        Flaw::Empty(2),
        Flaw::Long(3, 4),
        Flaw::Headless(5),
        Flaw::Reopened(6),
        Flaw::Unended(7),
        Flaw::Descriptor(8),
        Flaw::Compact(9),
        Flaw::Signal(10),
        Flaw::Management(11),
        Flaw::Damaged(12),
        Flaw::Ordered,
        Flaw::Crowded(13, 14),
        Flaw::Sequential,
        Flaw::Parts(15),
        Flaw::Unused(16, 17),
        Flaw::Overlong(18),
        Flaw::Endless(19),
        Flaw::Misplaced(20),
        Flaw::Exhausted(21, 22),
        Flaw::Grown(23, 24),
        Flaw::Leftover(25),
    ];
    assert_eq!(all.len(), Flaw::COUNT);
    assert!(all.iter().map(|f| f.index()).eq(0..Flaw::COUNT));
    let values: Vec<_> = all
        .iter()
        .flat_map(|f| f.values())
        .filter(|v| *v != 0)
        .collect();
    assert_eq!(values, (1..=25).collect::<Vec<u32>>());
    let texts: BTreeSet<_> = all.iter().map(|f| fault(*f).to_string()).collect();
    assert_eq!(texts.len(), Flaw::COUNT);
    assert!(fault(all[2]).to_string().contains("Long(3, 4)"));
}

#[test]
fn a_statistics_event_says_which_table_does_not_fit() {
    let event = |counts: &[u32; 7], words: usize| {
        let mut out = vec![0u8; 2048];
        let mut w = Writer::command(&mut out, 0x1d004).unwrap();
        w.words(70, counts).unwrap();
        w.words(17, &vec![0; words]).unwrap();
        let n = w.finish();
        out.truncate(n);
        Event::parse(&out).map(drop)
    };
    let table = |i, end, len| Err(Error::Device(Fault::Table(i, end, len)));
    assert_eq!(event(&[1, 0, 0, 1, 0, 0, 0], 5), Ok(()));
    assert_eq!(event(&[1, 0, 0, 2, 0, 0, 0], 5), table(2, 40, 20));
    assert_eq!(event(&[4, 1, 0, 1, 0, 0, 0], 48), table(2, 200, 192));
    assert_eq!(event(&[4, 1, 0, 0, 0, 0, 0], 44), table(0, 180, 176));
    // As a WCN3990 sent it: 60 bytes after what the counts name.
    assert_eq!(event(&[4, 1, 0, 0, 0, 0, 0], 60), Ok(()));
}
