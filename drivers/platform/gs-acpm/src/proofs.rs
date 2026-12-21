//! Sequence exclusion, SRAM arithmetic and cursor wrap.
use crate::{
    Region, Tag,
    channel::{SEQUENCE, advance, next_tag},
};
#[kani::proof]
fn ring() {
    let n: u32 = kani::any();
    let len: u32 = kani::any();
    kani::assume(n < len);
    let i = advance(n, len);
    assert!(i < len);
    assert!(i == 0 || i == n + 1);
}
#[kani::proof]
fn tags() {
    let busy: u64 = kani::any();
    let last: u8 = kani::any();
    if let Some(t) = next_tag(last, busy) {
        assert!((1..64).contains(&t.number()));
        assert_eq!(busy & (1 << t.number()), 0);
        let header: u32 = kani::any();
        let value = (header & !SEQUENCE) | (u32::from(t.number()) << 16);
        assert_eq!(Tag::parse(value), Some(t));
    } else {
        assert_eq!(busy | 1, u64::MAX);
    }
}
#[kani::proof]
fn aperture() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let limit: u32 = kani::any();
    if let Ok(r) = Region::check(a, b, limit) {
        assert!(r.start() + r.bytes() <= limit);
        assert!(r.start() & 3 == 0);
        assert!(r.overlaps(r));
    }
}

#[kani::proof]
fn accounting() {
    use crate::power::Resource;
    let sample = Resource {
        begin: kani::any(),
        end: kani::any(),
        total: kani::any(),
        count: kani::any(),
    };
    let now: u64 = kani::any();
    let n = sample.ticks(now);
    assert!(n >= sample.total);
    if sample.begin <= sample.end || now <= sample.begin {
        assert_eq!(n, sample.total);
    } else if n != u64::MAX {
        assert_eq!(n - sample.total, now - sample.begin);
    }
}
#[kani::proof]
fn counters() {
    use crate::power::{Snapshot, Table};
    let data: [u32; 8] = kani::any();
    let Snapshot::Pmu(r) = Table::Pmu.decode(&data).unwrap() else {
        panic!()
    };
    assert_eq!(r.count as u32, data[0]);
    assert_eq!((r.count >> 32) as u32, data[1]);
    assert_eq!(r.total as u32, data[2]);
    assert_eq!(r.begin as u32, data[4]);
    assert_eq!(r.end >> 32, u64::from(data[7]));
}
#[kani::proof]
fn slots() {
    use crate::power::{Snapshot, Table};
    let data = [0; 96];
    let Snapshot::Core(cores) = Table::Core.decode(&data).unwrap() else {
        panic!()
    };
    let slot: usize = kani::any();
    assert_eq!(cores.cluster(slot).is_some(), slot < 3);
    assert_eq!(cores.cpu(slot).is_some(), slot < 9);
}

#[kani::proof]
fn log_distance() {
    let (a, b, n): (u32, u32, u32) = kani::any();
    kani::assume(a < n && b < n);
    let d = crate::log::distance(a, b, n);
    assert!(d < n);
    assert_eq!(d == 0, a == b);
    let total = u64::from(a) + u64::from(d);
    assert_eq!(
        total,
        if b < a {
            u64::from(b) + u64::from(n)
        } else {
            u64::from(b)
        }
    );
}

#[kani::proof]
fn log_fields() {
    let words: [u32; 4] = kani::any();
    let r = crate::log::Record(words);
    assert!(r.id() < 16);
    if let Some(t) = r.ticks() {
        assert_eq!(t >> 24, u64::from(words[1]));
        assert_eq!(t as u32 & 0xff_ffff, words[0] & 0xff_ffff);
        assert_eq!(r.text_offset(), Some(words[2] & 0xff_ffff));
        assert!(!r.raw());
    } else {
        assert_eq!(r.text_offset(), None);
        assert!(r.raw());
    }
}
