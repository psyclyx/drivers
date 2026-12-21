//! Arithmetic and resource invariants with symbolic addresses and flags.
use crate::Session;
use q6::{memory::Region, voice::Version};
#[kani::proof]
fn overlap_matches_widened_ranges() {
    let a = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let b = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let x = u128::from(a.address);
    let y = u128::from(b.address);
    let intersects =
        a.bytes != 0 && b.bytes != 0 && x < y + u128::from(b.bytes) && y < x + u128::from(a.bytes);
    assert_eq!(a.overlaps(b), intersects);
    assert_eq!(a.overlaps(b), b.overlaps(a));
}
#[kani::proof]
fn call_readiness_requires_all_graph_owners() {
    let mut s = Session::empty(Version::V24);
    s.manager = if kani::any() { Some(1) } else { None };
    s.stream = if kani::any() { Some(2) } else { None };
    s.processor = if kani::any() { Some(3) } else { None };
    s.enabled = kani::any();
    s.committed = kani::any();
    s.processor_bound = kani::any();
    s.stream_bound = kani::any();
    s.dual = kani::any();
    s.shared = kani::any();
    if s.ready() {
        assert!(s.manager.is_some() && s.stream.is_some() && s.processor.is_some());
        assert!(s.enabled && s.committed && s.processor_bound);
        assert!(s.dual || s.stream_bound);
        assert!(!s.shared);
    }
}
#[kani::proof]
fn subranges_stay_within_the_mapped_page() {
    use hw::{BusAddr, dma::HostDma};
    let data = HostDma::new([0; 4096], BusAddr(0x3000));
    let w = crate::Window::new(data, crate::Role::Tables).unwrap();
    let offset: u32 = kani::any();
    let bytes: u32 = kani::any();
    if let Ok(r) = w.subrange(offset, bytes) {
        assert!(bytes != 0 && offset + bytes <= 4096);
        assert_eq!(r.address, 0x3000 + u64::from(offset));
        assert!(r.address + u64::from(bytes) <= 0x4000);
    } else {
        assert!(bytes == 0 || u64::from(offset) + u64::from(bytes) > 4096);
    }
}
