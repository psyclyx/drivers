//! Route selection and packet ownership properties.
use crate::{Endpoint, Route, Slot};
use gpr::Header;
fn selector() -> Route {
    let route = match kani::any::<u8>() % 3 {
        0 => Route::Port(kani::any()),
        1 => Route::Range(kani::any(), kani::any()),
        _ => Route::Rest,
    };
    kani::assume(route.valid());
    route
}
#[kani::proof]
fn overlap_has_a_witness() {
    let (a, b) = (selector(), selector());
    assert_eq!(a.overlaps(b), b.overlaps(a));
    if let (true, Route::Range(first, _), Route::Range(other, _)) = (a.overlaps(b), a, b) {
        let port = first.max(other);
        assert!(a.names(port) && b.names(port));
    }
}
#[kani::proof]
fn disjoint_selectors_are_exclusive() {
    let (a, b) = (selector(), selector());
    kani::assume(!a.overlaps(b));
    let port = kani::any();
    assert!(!a.names(port) || !b.names(port));
}
#[kani::proof]
fn exact_port_matches_all_bits() {
    let (value, port) = (kani::any(), kani::any());
    assert_eq!(Route::Port(value).names(port), value == port);
    assert!(!Route::Rest.names(port));
}
#[kani::proof]
#[kani::unwind(4)]
fn full_queue_preserves_oldest() {
    let routes = [Route::Port(3)];
    let mut storage = [0; gpr::HEADER];
    let mut slots = [Slot::new(&mut storage)];
    let mut e = Endpoint::new(&routes, &mut slots);
    let header = Header::adsp(3, 1, kani::any(), kani::any());
    let bytes = kani::any::<[u8; gpr::HEADER]>();
    assert!(e.push(header, &bytes));
    assert!(!e.push(header, &[0; gpr::HEADER]));
    assert!(e.pop(&mut [0; 2]).is_err());
    assert_eq!(e.peek(), Some((header, gpr::HEADER)));
    let mut out = [0; gpr::HEADER];
    assert_eq!(e.pop(&mut out), Ok(Some(gpr::HEADER)));
    let index = kani::any::<usize>();
    kani::assume(index < gpr::HEADER);
    assert_eq!(out[index], bytes[index]);
    assert_eq!(e.pending(), 0);
    assert!(e.peek().is_none());
}
