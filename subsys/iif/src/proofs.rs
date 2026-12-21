//! Direct table bounds and signaling invariants.
use crate::{
    Definition, Failure, Grants, IDS, Ip, Kind, Point, Progress, Sample, TABLE_BYTES,
    tables::offset,
};

#[kani::proof]
fn granted_id_bounds() {
    let ip = Ip::from_raw(kani::any());
    if let Some(ip) = ip {
        let first: u16 = kani::any();
        let count: u16 = kani::any();
        if Grants::NONE.with(ip, first, count).is_ok() {
            assert!(first + count <= IDS);
            let i: u16 = kani::any();
            if i < count {
                let id = ip.base() + first + i;
                assert_eq!(id / IDS, ip as u16);
                assert!(offset(id) + 8 <= TABLE_BYTES);
            }
        }
    }
}
#[kani::proof]
fn single_progress_is_monotonic() {
    let old: u16 = kani::any();
    let sample = Sample {
        progress: Progress::Remaining(old),
        error: None,
    };
    if let Ok(new) = sample.observe(kani::any(), Kind::Single) {
        let Progress::Remaining(n) = new.progress else {
            panic!()
        };
        assert!(n <= old);
        assert_eq!(new.ready(0), n == 0);
    }
}
#[kani::proof]
fn error_is_sticky() {
    let sample = Sample {
        progress: Progress::Timeline(kani::any()),
        error: Some(Failure::Aborted),
    };
    if let Ok(v) = sample.observe(
        kani::any(),
        Kind::Reusable {
            timeout: kani::any(),
        },
    ) {
        assert_eq!(v.error, sample.error);
        assert!(v.ready(255));
    }
}
#[kani::proof]
fn signal_never_wraps() {
    let n: u16 = kani::any();
    let sample = Sample {
        progress: Progress::Remaining(n),
        error: None,
    };
    let next = sample.step(Kind::Single, None);
    assert_eq!(next.is_err(), n == 0);
    if n > 0 {
        assert_eq!(next.unwrap().progress, Progress::Remaining(n - 1));
    }
}
#[kani::proof]
fn reusable_deadline() {
    let n: u8 = kani::any();
    let timeout: u8 = kani::any();
    let sample = Sample {
        progress: Progress::Timeline(n),
        error: None,
    };
    let next = sample.step(Kind::Reusable { timeout }, None).unwrap();
    assert_eq!(next.progress, Progress::Timeline(n.saturating_add(1)));
    assert_eq!(next.error.is_some(), u16::from(n) + 1 >= u16::from(timeout));
}
#[kani::proof]
fn interval_crossing() {
    let p = Point {
        start: kani::any(),
        count: kani::any(),
    };
    let before: u8 = kani::any();
    let after: u8 = kani::any();
    let lower = u16::from(before) + 1;
    let limit = u16::from(p.start) + u16::from(p.count);
    assert_eq!(
        p.crossed(before, after),
        p.start > 0 && p.count > 0 && after > before && after >= p.start && lower < limit
    );
}
#[kani::proof]
fn initial_encoding() {
    let n: u16 = kani::any();
    let d = Definition::single(Ip::Dsp, n);
    if let Ok(s) = d.initial() {
        let (_, bytes) = Sample::initial_words(d);
        assert_eq!(s.observe(bytes, d.kind), Ok(s));
        assert!(!s.ready(0));
    }
}
