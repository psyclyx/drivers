//! Hardware ID ranges.
use crate::{Ids, TraceId};
#[kani::proof]
fn trace_id_bounds() {
    let id: u8 = kani::any();
    let width: u8 = kani::any();
    if let Some(v) = TraceId::new(id) {
        assert!(id > 0 && id < 112);
        assert_eq!(v.get(), id);
        if width < 8 {
            assert_eq!(v.fits(width), v.get() >> width == 0);
        } else {
            assert!(!v.fits(width));
        }
    } else {
        assert!(id == 0 || id >= 112);
    }
}
#[kani::proof]
fn trace_id_reservations() {
    let id: u8 = kani::any();
    kani::assume(id > 0 && id < 112);
    let v = TraceId::new(id).unwrap();
    let mut ids = Ids::default();
    assert!(ids.reserve(v));
    assert!(!ids.reserve(v));
    ids.release(v);
    assert!(!ids.reserved(v));
}

#[kani::proof]
fn last_port() {
    let mask: u32 = kani::any();
    let mut ports = crate::Ports::<32>::new(mask | 0x8000_0000).unwrap();
    assert!(ports.acquire(31).unwrap());
    assert!(!ports.acquire(31).unwrap());
    assert_eq!(ports.enabled(), 1 << 31);
    assert!(!ports.release(31).unwrap());
    assert_eq!(ports.users(31), Ok(1));
    assert!(ports.release(31).unwrap());
    assert_eq!(ports.enabled(), 0);
    assert!(ports.release(31).is_err());
}
