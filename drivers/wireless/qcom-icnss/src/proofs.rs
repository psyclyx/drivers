//! Bounds on shared memory, voltage windows and fragmented transfers.
use crate::{
    Msa, Permissions, Thresholds,
    provision::copy_update,
    wlfw::{Diagnostic, Fragment, Region},
};
#[kani::proof]
fn carveout_bounds() {
    let area = Msa {
        base: kani::any(),
        size: kani::any(),
        permissions: Permissions::Fixed,
    };
    let r = Region {
        address: kani::any(),
        size: kani::any(),
        secure: kani::any(),
    };
    if area.contains(r) {
        assert!(area.valid());
        assert!(r.address >= area.base && r.size != 0);
        assert!(r.address + u64::from(r.size) <= area.base + u64::from(area.size));
    }
}

#[kani::proof]
fn diagnostic_bounds() {
    let area = Msa {
        base: kani::any(),
        size: kani::any(),
        permissions: Permissions::Fixed,
    };
    let event = Diagnostic {
        offset: kani::any(),
        length: kani::any(),
    };
    if let Some(record) = area.hang(event) {
        assert!(record.length > 0 && record.length <= 400);
        assert!(record.offset + u32::from(record.length) <= area.size);
    }
}

#[kani::proof]
fn trip_window() {
    let t = Thresholds {
        low: kani::any(),
        high: kani::any(),
        guard: kani::any(),
    };
    let v: u32 = kani::any();
    if let Some(sample) = t.sample(v) {
        if let Some(lo) = sample.low {
            assert!(lo <= v);
        }
        if let Some(hi) = sample.high {
            assert!(hi >= v);
        }
        assert!(sample.low.is_some() || sample.high.is_some());
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn fragment_extent() {
    let mut dst = [0; 8];
    let offset = kani::any();
    let last = kani::any();
    let part = Fragment {
        file: 0,
        total: 8,
        segment: 3,
        data: &[7; 2],
        last,
    };
    if let Ok(end) = copy_update(part, &mut dst, 0, 3, offset) {
        assert_eq!(end, offset + 2);
        assert!(end <= 8);
        assert_eq!(end == 8, last);
        assert_eq!(dst[offset], 7);
    }
}

#[kani::proof]
fn assignments_disjoint() {
    let area = Msa {
        base: kani::any(),
        size: kani::any(),
        permissions: Permissions::Fixed,
    };
    let region = || Region {
        address: kani::any(),
        size: kani::any(),
        secure: kani::any(),
    };
    let a = region();
    let b = region();
    if area.contains(a) && area.contains(b) {
        let first = a.address.max(b.address);
        let end = (a.address + u64::from(a.size)).min(b.address + u64::from(b.size));
        assert_eq!(Msa::overlap(a, b), first < end);
        assert_eq!(Msa::overlap(a, b), Msa::overlap(b, a));
    }
}
