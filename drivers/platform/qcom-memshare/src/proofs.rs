//! Exclusive grant limits, page and guard geometry.
use crate::{
    Client, Key, Policy, Processor, Profile,
    control::vm,
    heap::{layout, overlaps},
};
use scm::memory::{HLOS, Region};
#[kani::proof]
fn vmid_excludes_host() {
    let id: u8 = kani::any();
    if vm(id) {
        let mask = 1u64 << id;
        assert_ne!(mask, 1 << HLOS);
        assert_eq!(mask.count_ones(), 1);
    } else {
        assert!(id >= 64 || id == HLOS);
    }
}
#[kani::proof]
fn payload_padding() {
    let bytes: u32 = kani::any();
    let guard: bool = kani::any();
    if let Some((size, total)) = layout(bytes, 4096, guard) {
        assert!(bytes != 0 && size >= bytes as usize);
        assert_eq!(size % 4096, 0);
        assert!(size - (bytes as usize) < 4096);
        assert_eq!(total - size, if guard { 4096 } else { 0 });
    }
}
#[kani::proof]
fn invalid_alignment() {
    let page: usize = kani::any();
    let size: u32 = kani::any();
    kani::assume(page < 4096 || !page.is_power_of_two());
    assert_eq!(layout(size, page, true), None);
}
#[kani::proof]
fn disjoint_regions() {
    let a = Region {
        base: kani::any(),
        size: kani::any(),
    };
    let b = Region {
        base: kani::any(),
        size: kani::any(),
    };
    assert_eq!(overlaps(a, b), overlaps(b, a));
    if !overlaps(a, b) {
        assert!(a.end().unwrap() <= b.base || b.end().unwrap() <= a.base);
    }
}
#[kani::proof]
fn invalid_bounds_fail_closed() {
    let a = Region {
        base: kani::any(),
        size: kani::any(),
    };
    let b = Region {
        base: kani::any(),
        size: kani::any(),
    };
    kani::assume(a.end().is_none());
    assert!(overlaps(a, b));
}
#[kani::proof]
fn empty_reservation() {
    let profile = Profile {
        peer: kani::any::<u8>(),
        key: Key {
            processor: Processor::Modem,
            client: kani::any(),
        },
        maximum: kani::any(),
        policy: Policy::Dynamic,
        guard: kani::any(),
        vmid: kani::any(),
    };
    let client = Client::<_, ()>::new(profile);
    assert_eq!(client.profile(), profile);
    assert!(client.lease().is_none());
    assert!(!client.stale());
}
