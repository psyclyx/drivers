//! Client map, records in both directions, wrap, full rings and bad input.
mod common;
use common::{CLIENTS, World, ready};
use hw::{Fence, NopHal, dma::HostDma, testing::ZeroMmio};
use probe::{AsRecord, DmaOp, Record};
use proptest::prelude::*;
use qcom_smem::{Config, Controller as Smem};
use qcom_smem_mailbox::{Error, Fault, Invalid, Mailbox, Message, Unsupported, wire};
use qcom_smem_mailbox_model::{Client, Record as Sent, Way, image};
use sim::DMA_BASE;
use std::collections::VecDeque;

fn stamp(ticks: u64) -> Sent {
    Sent {
        kind: 0,
        data: ticks.to_le_bytes().to_vec(),
    }
}
#[test]
fn waits_for_the_modem() {
    let mut w = World::new();
    assert!(w.attach().unwrap().is_none());
    let peer = w.boot(&CLIENTS);
    w.s.with_bus(|b| b.write_u32_le(peer.base(), 0));
    assert!(w.attach().unwrap().is_none());
    w.s.with_bus(|b| b.write_u32_le(peer.base(), wire::START));
    let mut m = w.attach().unwrap().unwrap();
    let ids: Vec<_> = m.channels().map(|c| c.id).collect();
    assert_eq!(ids, [0, 5]);
    let mem = w.mem.memory().unwrap();
    assert_eq!(m.open(1), Err(Invalid::Client.into()));
    assert_eq!(m.write(&w.s, mem, 0, 0, &[]), Err(Invalid::State.into()));
    m.open(0).unwrap();
    assert_eq!(m.open(0), Err(Invalid::State.into()));
    m.write(&w.s, mem, 0, 0, &[]).unwrap().unwrap();
}
#[test]
fn records_cross_both_rings() {
    let (mut w, peer, mut m) = ready();
    let mem = w.mem.memory().unwrap();
    // 60 usable bytes, 12 for the time and 8 for this record.
    assert_eq!(m.write(&w.s, mem, 0, 77, b"abc"), Ok(Some(40)));
    w.s.with_bus(|b| {
        assert_eq!(peer.take(b, 0), Some(stamp(77)));
        let data = b"abc".to_vec();
        assert_eq!(peer.take(b, 0), Some(Sent { kind: 1, data }));
        assert_eq!(peer.take(b, 0), None);
        peer.send(b, 1, Some(9), 1, b"hello");
        peer.send(b, 1, None, 7, b"");
    });
    let mut dst = [0; 16];
    assert_eq!(m.read(&w.s, mem, 0, &mut dst), Ok(None));
    assert_eq!(m.pending(mem, 5), Ok(28));
    // A short buffer loses nothing, the time included.
    let short = m.read(&w.s, mem, 5, &mut dst[..4]);
    assert_eq!(short, Err(Invalid::Length.into()));
    let first = Message {
        kind: 1,
        length: 5,
        ticks: Some(9),
    };
    assert_eq!(m.read(&w.s, mem, 5, &mut dst), Ok(Some(first)));
    assert_eq!(&dst[..5], b"hello");
    let second = Message {
        kind: 7,
        length: 0,
        ticks: None,
    };
    assert_eq!(m.read(&w.s, mem, 5, &mut dst), Ok(Some(second)));
    assert_eq!(m.read(&w.s, mem, 5, &mut dst), Ok(None));
}
#[test]
fn full_ring_refuses_without_change() {
    let (mut w, peer, mut m) = ready();
    let mem = w.mem.memory().unwrap();
    // A record that takes all 64 bytes would look like an empty ring.
    assert_eq!(
        m.write(&w.s, mem, 0, 1, &[1; 48]),
        Err(Invalid::Length.into())
    );
    assert_eq!(m.write(&w.s, mem, 0, 1, &[1; 44]), Ok(Some(0)));
    let before = w.s.with_bus(|b| peer.indices(b, 0, Way::Out));
    assert_eq!(m.write(&w.s, mem, 0, 2, &[]), Ok(None));
    assert_eq!(w.s.with_bus(|b| peer.indices(b, 0, Way::Out)), before);
    w.s.with_bus(|b| {
        assert_eq!(peer.take(b, 0), Some(stamp(1)));
        assert_eq!(peer.take(b, 0).unwrap().data, [1; 44]);
    });
    assert_eq!(m.write(&w.s, mem, 0, 2, &[]), Ok(Some(44)));
}
#[test]
fn index_at_the_end_means_zero() {
    let (mut w, peer, mut m) = ready();
    // The vendor writer leaves the head there after some padded records.
    w.s.with_bus(|b| {
        peer.set_indices(b, 0, Way::In, 56, 56);
        peer.push(b, 0, &[1, 0, 8, 0, 1, 2, 3, 4]);
        peer.set_indices(b, 0, Way::In, 64, 56);
    });
    let mem = w.mem.memory().unwrap();
    let mut dst = [0; 4];
    let got = m.read(&w.s, mem, 0, &mut dst).unwrap().unwrap();
    assert_eq!((got.length, dst), (4, [1, 2, 3, 4]));
    assert_eq!(w.s.with_bus(|b| peer.indices(b, 0, Way::In)), (64, 0));
    assert_eq!(m.read(&w.s, mem, 0, &mut dst), Ok(None));
}
#[test]
fn malformed_records_empty_the_ring() {
    for bad in [
        // Shorter than its header, longer than the ring content, and a time
        // record of the wrong size.
        &[1, 0, 3, 0][..],
        &[1, 0, 9, 0, 0, 0, 0, 0],
        &[0, 0, 8, 0, 0, 0, 0, 0],
    ] {
        let (mut w, peer, mut m) = ready();
        w.s.with_bus(|b| peer.push(b, 0, bad));
        let mem = w.mem.memory().unwrap();
        let mut dst = [0; 16];
        assert_eq!(m.read(&w.s, mem, 0, &mut dst), Err(Fault::Record.into()));
        assert_eq!(m.read(&w.s, mem, 0, &mut dst), Ok(None));
        w.s.with_bus(|b| peer.send(b, 0, None, 1, b"next"));
        assert_eq!(m.read(&w.s, mem, 0, &mut dst).unwrap().unwrap().length, 4);
        assert_eq!(&dst[..4], b"next");
    }
}
#[test]
fn time_waits_for_its_record() {
    let (mut w, peer, mut m) = ready();
    let mem = w.mem.memory().unwrap();
    w.s.with_bus(|b| peer.push(b, 0, &[0, 0, 12, 0, 8, 0, 0, 0, 0, 0, 0, 0]));
    assert_eq!(m.read(&w.s, mem, 0, &mut []), Ok(None));
    assert_eq!(m.pending(mem, 0), Ok(12));
    w.s.with_bus(|b| peer.send(b, 0, None, 1, &[]));
    let got = m.read(&w.s, mem, 0, &mut []).unwrap().unwrap();
    assert_eq!(got.ticks, Some(8));
}
/// What happened to shared memory: a fence, or an access and its offset.
fn order(w: &World) -> Vec<(char, usize)> {
    let records = w.s.records();
    let pick = records.iter().filter_map(|r| match r.as_record() {
        Record::Fence(f) => Some((if f == Fence::Full { 'F' } else { 'f' }, 0)),
        Record::Dma(d) if d.op == DmaOp::Write => Some(('w', d.offset)),
        Record::Dma(d) if d.op == DmaOp::Read => Some(('r', d.offset)),
        _ => None,
    });
    pick.collect()
}
#[test]
fn indices_are_ordered_against_data() {
    let (mut w, peer, mut m) = ready();
    let item = (peer.base().0 - DMA_BASE.0) as usize;
    w.s.with_bus(|b| peer.send(b, 0, None, 1, b"data"));
    let mem = w.mem.memory().unwrap();
    w.s.clear_trace();
    m.read(&w.s, mem, 0, &mut [0; 4]).unwrap().unwrap();
    let t = order(&w);
    let tail = t.iter().position(|v| *v == ('w', item + 84)).unwrap();
    assert_eq!(t[tail - 1].0, 'F', "{t:?}");
    assert!(t[..tail].iter().any(|v| *v == ('r', item + 92)), "{t:?}");
    assert!(!t[tail..].iter().any(|v| v.0 == 'r'), "{t:?}");
    let mem = w.mem.memory().unwrap();
    w.s.clear_trace();
    m.write(&w.s, mem, 0, 0, b"data").unwrap().unwrap();
    let t = order(&w);
    // The outgoing ring starts after the incoming one.
    let head = t.iter().position(|v| *v == ('w', item + 152)).unwrap();
    assert_eq!(t[head - 1].0, 'f', "{t:?}");
    assert!(!t[head + 1..].iter().any(|v| v.0 == 'w'), "{t:?}");
}
#[test]
fn bad_indices_touch_nothing() {
    for raw in [2, 68, u32::MAX] {
        let (mut w, peer, mut m) = ready();
        w.s.with_bus(|b| {
            peer.set_indices(b, 0, Way::In, raw, 0);
            peer.set_indices(b, 0, Way::Out, 0, raw);
        });
        let mem = w.mem.memory().unwrap();
        let bad = Error::from(Fault::Index(raw));
        assert_eq!(m.read(&w.s, mem, 0, &mut []), Err(bad));
        assert_eq!(m.pending(mem, 0), Err(bad));
        assert_eq!(m.write(&w.s, mem, 0, 0, &[]), Err(bad));
        assert_eq!(w.s.with_bus(|b| peer.indices(b, 0, Way::In)), (raw, 0));
        assert_eq!(w.s.with_bus(|b| peer.indices(b, 0, Way::Out)), (0, raw));
    }
}
#[test]
fn close_empties_both_rings() {
    let (mut w, peer, mut m) = ready();
    w.s.with_bus(|b| peer.send(b, 0, Some(1), 1, b"stale"));
    let mem = w.mem.memory().unwrap();
    m.write(&w.s, mem, 0, 1, b"stale").unwrap().unwrap();
    m.close(&w.s, mem, 0).unwrap();
    assert_eq!(m.pending(mem, 0), Err(Invalid::State.into()));
    assert_eq!(m.close(&w.s, mem, 0), Err(Invalid::State.into()));
    assert_eq!(w.s.with_bus(|b| peer.take(b, 0)), None);
    m.open(0).unwrap();
    assert_eq!(m.pending(mem, 0), Ok(0));
}
#[test]
fn map_is_checked() {
    let good = image(&CLIENTS);
    let parsed = wire::map(&good[..]).unwrap().unwrap();
    assert_eq!(parsed.iter().flatten().count(), 2);
    assert_eq!(wire::map(&good[..76]), Err(Fault::Map.into()));
    // Word and value: both cookies, a repeated client, a channel over the
    // map, over its neighbour, off a word, past the item and an odd size.
    for (word, value) in [
        (0, 1),
        (19, 0),
        (7, 0),
        (4, 76),
        (8, 84),
        (8, 226),
        (8, 0xffff_fff0),
        (5, 62),
        (9, 132),
    ] {
        let mut bad = good.clone();
        bad[4 * word..4 * word + 4].copy_from_slice(&u32::to_le_bytes(value));
        assert_eq!(wire::map(&bad[..]), Err(Fault::Map.into()), "word {word}");
    }
    let mut new = good;
    new[4] = 2;
    assert_eq!(wire::map(&new[..]), Err(Unsupported::Version(2).into()));
}
#[test]
fn foreign_memory_is_refused() {
    let (w, _, mut m) = ready();
    let mut other = w.s.alloc(common::LEN, 4096);
    assert_eq!(m.pending(&mut other, 0), Err(Invalid::Memory.into()));
}
#[test]
fn attach_is_send() {
    fn send<T: Send>(_: &T) {}
    let mut mem = Smem::new(
        ZeroMmio,
        HostDma::new([0; common::LEN], DMA_BASE),
        Config::APPS,
    )
    .unwrap();
    let f = Mailbox::attach(&NopHal, &mut mem);
    send(&f);
    println!("attach {} bytes", size_of_val(&f));
}
proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]
    /// Any mix of traffic arrives in order, for any ring size and position.
    #[test]
    fn traffic(
        size in 5_u32..20,
        start in 0_u32..20,
        steps in proptest::collection::vec((0_u8..4, proptest::collection::vec(any::<u8>(), 0..40)), 1..60),
    ) {
        let size = 4 * size;
        let start = 4 * start % size;
        let mut w = World::new();
        let peer = w.boot(&[Client { id: 3, read: size, write: size }]);
        w.s.with_bus(|b| {
            peer.set_indices(b, 0, Way::In, start, start);
            peer.set_indices(b, 0, Way::Out, start, start);
        });
        let mut m = w.attach().unwrap().unwrap();
        m.open(3).unwrap();
        let mem = w.mem.memory().unwrap();
        let (mut up, mut down) = (VecDeque::new(), VecDeque::new());
        let (mut sent, mut held) = (0_usize, 0_usize);
        for (n, (step, data)) in steps.into_iter().enumerate() {
            let need = wire::record(data.len());
            let room = size as usize - 4;
            match step {
                0 => {
                    let got = m.write(&w.s, mem, 3, n as u64, &data);
                    if need > room {
                        prop_assert_eq!(got, Err(Invalid::Length.into()));
                    } else if sent + need > room {
                        prop_assert_eq!(got, Ok(None));
                    } else {
                        sent += need;
                        prop_assert_eq!(got, Ok(Some(room - sent)));
                        up.push_back((n as u64, data));
                    }
                }
                1 => {
                    let got = w.s.with_bus(|b| peer.take(b, 0));
                    if let Some((ticks, data)) = up.pop_front() {
                        prop_assert_eq!(got, Some(stamp(ticks)));
                        sent -= wire::record(data.len());
                        let got = w.s.with_bus(|b| peer.take(b, 0));
                        prop_assert_eq!(got, Some(Sent { kind: 1, data }));
                    } else {
                        prop_assert_eq!(got, None);
                    }
                }
                2 => if held + need <= room {
                    held += need;
                    w.s.with_bus(|b| peer.send(b, 0, Some(n as u64), 1, &data));
                    down.push_back((n as u64, data));
                },
                _ => {
                    let mut dst = [0; 40];
                    let got = m.read(&w.s, mem, 3, &mut dst).unwrap();
                    if let Some((ticks, data)) = down.pop_front() {
                        held -= wire::record(data.len());
                        let want = Message { kind: 1, length: data.len(), ticks: Some(ticks) };
                        prop_assert_eq!(got, Some(want));
                        prop_assert_eq!(&dst[..data.len()], &data[..]);
                    } else {
                        prop_assert_eq!(got, None);
                    }
                }
            }
            prop_assert_eq!(m.pending(mem, 3), Ok(held));
        }
    }
    /// No ring content or index makes a read fail to end or touch other
    /// memory.
    #[test]
    fn hostile_ring(bytes in proptest::collection::vec(any::<u8>(), 64), head in any::<u32>(), tail in 0_u32..17) {
        let (mut w, peer, mut m) = ready();
        let head = if head % 3 == 0 { head } else { head % 17 * 4 };
        w.s.with_bus(|b| {
            peer.push(b, 0, &bytes);
            peer.set_indices(b, 0, Way::In, head, 4 * tail);
        });
        let mem = w.mem.memory().unwrap();
        let mut dst = [0; 64];
        for _ in 0..17 {
            match m.read(&w.s, mem, 0, &mut dst) {
                Ok(Some(_)) => {}
                Ok(None) => return Ok(()),
                Err(e) if e == Fault::Record.into() => {
                    prop_assert_eq!(m.pending(mem, 0), Ok(0));
                }
                Err(e) => {
                    prop_assert_eq!(e, Fault::Index(head).into());
                    return Ok(());
                }
            }
        }
        prop_assert!(false, "ring never ran empty");
    }
}
