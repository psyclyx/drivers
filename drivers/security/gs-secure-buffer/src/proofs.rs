//! Secure aperture, tag and allocation bounds.
use crate::{Config, Kind, wire};

#[kani::proof]
fn packing() {
    let (a, id): (u32, u32) = kani::any();
    let tag = wire::tag(a, id);
    assert_eq!(tag >> 32, u64::from(a));
    assert_eq!(tag as u32, id);
}
#[kani::proof]
fn span() {
    let start: u64 = kani::any();
    let size: u32 = kani::any();
    kani::assume(size != 0);
    if let Ok(s) = wire::window(start, size, 65536) {
        assert!(s.addr.0 >= wire::BASE);
        assert!(s.end() <= wire::END);
        assert!(s.addr.is_aligned(65536));
    }
}
#[kani::proof]
fn sizes() {
    let cfg = Config {
        protection_id: 1,
        alignment: 65536,
        kind: if kani::any() {
            Kind::Contiguous
        } else {
            Kind::Chunks
        },
        video_padding: kani::any(),
        dynamic: false,
    };
    let n: u32 = kani::any();
    if let Ok(plan) = cfg.layout(n) {
        assert_ne!(n, 0);
        assert!(plan.bytes >= n);
        assert_eq!(plan.chunk_size * plan.count, plan.bytes);
        assert_eq!(plan.bytes & 65535, 0);
        assert!(u64::from(plan.bytes) <= wire::END - wire::BASE);
    }
}
