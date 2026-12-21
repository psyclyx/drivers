//! Routing proofs.
use crate::{Config, Route};
#[kani::proof]
fn signal_id() {
    let id: u32 = kani::any();
    if let Some(r) = Route::decode(id) {
        assert_eq!(id, r.packed());
        assert!(id != u32::MAX)
    } else {
        assert_eq!(id, u32::MAX);
    }
}
#[kani::proof]
fn route_bit() {
    let r = Route::new(kani::any(), kani::any());
    if Config::COMPUTE.supports(r) {
        assert!((r.client as usize) < 32);
        assert!((1u32 << r.signal).count_ones() == 1);
        assert!(Route::decode(r.packed()).is_some());
    }
}
