//! Link fields and per-port accounting.
use crate::{Funnel, Routes, wire};
#[kani::proof]
#[kani::unwind(10)]
fn priorities() {
    let f = Funnel {
        inputs: kani::any(),
        retained: kani::any(),
        hold: kani::any(),
        priority: kani::any(),
    };
    if let Ok(value) = f.priorities() {
        assert_eq!(value >> 24, 0);
        assert!(f.hold < 16 && f.inputs != 0 && f.retained & !f.inputs == 0);
        let i: usize = kani::any();
        kani::assume(i < 8);
        assert_eq!(value >> (3 * i) & 7, u32::from(f.priority[i]));
        if f.inputs & (1 << i) == 0 {
            assert_eq!(f.priority[i], 0);
        }
    }
}
#[kani::proof]
fn shared_paths() {
    let mask: u8 = kani::any();
    kani::assume(mask != 0);
    let i: u8 = kani::any();
    let mut routes = Routes::new(mask).unwrap();
    if let Ok(first) = routes.acquire(i) {
        assert!(first && i < 8 && mask & (1 << i) != 0);
        assert_eq!(routes.enabled(), 1 << i);
        assert!(!routes.acquire(i).unwrap());
        assert!(!routes.release(i).unwrap());
        assert_eq!(routes.users(i).unwrap(), 1);
        assert!(routes.release(i).unwrap());
        assert_eq!(routes.enabled(), 0);
    } else {
        assert!(i >= 8 || mask & (1 << i) == 0);
    }
}
#[kani::proof]
fn identity_and_filters() {
    let id: u32 = kani::any();
    let f: bool = kani::any();
    let part = id & 0xfff;
    let kind = if f {
        part == 0x908 || part == 0x9eb
    } else {
        part == 0x909 || part == 0x9ec
    };
    assert_eq!(
        wire::matches(hw::AmbaId(id), f),
        id >> 12 & 0xff == 0xbb && kind
    );
    let ports: u8 = kani::any();
    let [a, b] = wire::filters(ports);
    assert_eq!(a == 0, ports & 1 != 0);
    assert_eq!(b == 0, ports & 2 != 0);
    assert!(matches!(a, 0 | 255) && matches!(b, 0 | 255));
}
