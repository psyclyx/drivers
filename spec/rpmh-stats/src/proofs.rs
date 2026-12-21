//! Wire layout and accounting invariants.
use crate::{BYTES, Observation, Record};
#[kani::proof]
fn checked_offset() {
    let offset: usize = kani::any();
    let bytes = [0u8; BYTES + 3];
    assert_eq!(Record::parse_at(&bytes, offset).is_some(), offset <= 3);
}
#[kani::proof]
fn field_offsets() {
    let mut data = [0u8; BYTES];
    let version: u32 = kani::any();
    let duration: u64 = kani::any();
    data[..4].copy_from_slice(&version.to_le_bytes());
    data[24..].copy_from_slice(&duration.to_le_bytes());
    let r = Record::parse(&data).unwrap();
    assert_eq!(r.version, version);
    assert_eq!(r.accumulated, duration);
    assert_eq!(r.count, 0);
}
#[kani::proof]
fn open_interval() {
    let started: u64 = kani::any();
    let exited: u64 = kani::any();
    let now: u64 = kani::any();
    let base: u64 = kani::any();
    let r = Record {
        version: 0,
        count: 0,
        last_entered: started,
        last_exited: exited,
        accumulated: base,
    };
    if let Some(o) = r.observe(now) {
        assert!(started <= now && exited <= now);
        assert!(o.asleep >= base);
        if started > exited {
            assert_eq!(o.asleep - base, now - started);
        } else {
            assert_eq!(o.asleep, base);
        }
    }
}
#[kani::proof]
fn monotonicity() {
    let start = Observation {
        version: 0,
        count: kani::any(),
        now: kani::any(),
        asleep: kani::any(),
    };
    let end = Observation {
        version: 0,
        count: kani::any(),
        now: kani::any(),
        asleep: kani::any(),
    };
    if let Some(i) = end.since(start) {
        assert!(i.elapsed() > 0);
        assert!(i.asleep() <= i.elapsed());
        assert_eq!(i.entries() + start.count, end.count);
        assert_eq!(i.elapsed() + start.now, end.now);
        assert_eq!(i.asleep() + start.asleep, end.asleep);
    }
}
#[kani::proof]
fn completed_interval() {
    let old = Record {
        version: 1,
        count: kani::any(),
        last_entered: 0,
        last_exited: kani::any(),
        accumulated: kani::any(),
    };
    let start: u64 = kani::any();
    let end: u64 = kani::any();
    if let Some(r) = old.completed(start, end) {
        assert_eq!(r.count, old.count + 1);
        assert_eq!(r.accumulated - old.accumulated, end - start);
        assert!(start >= old.last_exited && !r.asleep());
    }
}
