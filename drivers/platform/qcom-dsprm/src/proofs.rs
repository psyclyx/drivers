//! Bounded wire, resource and vote checks.
use crate::{
    Application, Change, Command, Corner, Partition, Qos, Table, Thermal, control::Ack,
    stats::Header, wire,
};
#[kani::proof]
fn counter_window() {
    let qos = Qos {
        latency_us: kani::any(),
        max_hold_ms: kani::any(),
        ticks_per_ms: kani::any(),
    };
    let now: u64 = kani::any();
    let end: u64 = kani::any();
    let result = qos.check(now, end);
    if let Some(deadline) = result {
        assert!(deadline > now && deadline == end);
        assert!(deadline - now < u64::from(qos.max_hold_ms) * u64::from(qos.ticks_per_ms));
    }
    if qos.max_hold_ms == 0 || qos.ticks_per_ms == 0 {
        assert!(result.is_none());
    }
}
#[kani::proof]
fn vote_count() {
    let value: u32 = kani::any();
    let add = Change::Acquire.next(value);
    let remove = Change::Release.next(value);
    assert_eq!(add.is_ok(), value != u32::MAX);
    assert_eq!(remove.is_ok(), value != 0);
    if let Ok(n) = add {
        assert_eq!(Change::Release.next(n), Ok(value));
    }
}
#[kani::proof]
fn feature_extent() {
    let raw: u32 = kani::any();
    let h = Header::parse(raw);
    let start: usize = kani::any();
    let len: usize = kani::any();
    assert_eq!(
        raw,
        (u32::from(h.feature) << 28) | (u32::from(h.size) << 16) | u32::from(h.version)
    );
    if let Ok(end) = h.end(start, len) {
        assert!(end >= start + 4 && end <= len);
    }
}
#[kani::proof]
fn corner_response() {
    let first: u32 = kani::any();
    let next: u32 = kani::any();
    let a = Corner::parse(first);
    let b = Corner::parse(next);
    assert_eq!(a.is_ok(), first <= 8);
    if let (Ok(old), Ok(new)) = (a, b) {
        assert_eq!(
            Ack::expected(Command::Corner(new), old) == Ack::Corner,
            next == 0 || next > first
        );
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn thermal_levels() {
    let t = Thermal {
        hvx: kani::any(),
        cdsp: kani::any(),
    };
    let mut bytes = [0; wire::TX];
    let result = Command::Thermal(t).write(&mut bytes);
    assert_eq!(result.is_ok(), t.hvx <= 10 && t.cdsp <= 10);
    if result.is_ok() {
        assert_eq!(u16::from_le_bytes([bytes[4], bytes[5]]), t.hvx);
        assert_eq!(u16::from_le_bytes([bytes[6], bytes[7]]), t.cdsp);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn partition_ids() {
    let p = Partition {
        id: kani::any(),
        size: 0,
        flags: 0,
    };
    let q = Partition {
        id: kani::any(),
        ..p
    };
    let app = Application {
        id: kani::any(),
        partition: kani::any(),
    };
    let second = Application {
        id: kani::any(),
        partition: 0,
    };
    let table = Table {
        partitions: &[p, q],
        applications: &[app, second],
    };
    let valid = p.id < 2 && q.id < 2 && p.id != q.id && app.id != second.id && app.partition < 2;
    assert_eq!(table.validate().is_ok(), valid);
}
