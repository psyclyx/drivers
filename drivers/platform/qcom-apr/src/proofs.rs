//! Route selection and packet ownership properties.
use crate::{Endpoint, Route, Slot};
use apr::{Address, Header, domain, service};
fn pattern() -> Route {
    let r = Route {
        service: kani::any(),
        mask: kani::any(),
        value: kani::any(),
    };
    kani::assume(r.valid());
    r
}
#[kani::proof]
fn shared_selector_has_a_witness() {
    let a = pattern();
    let b = pattern();
    assert_eq!(a.overlaps(b), b.overlaps(a));
    if a.overlaps(b) {
        let addr = Address::new(domain::APPS, a.service, a.value | b.value);
        assert!(a.matches(addr) && b.matches(addr));
    }
}
#[kani::proof]
fn disjoint_selectors_are_exclusive() {
    let a = pattern();
    let b = pattern();
    kani::assume(!a.overlaps(b));
    let addr = Address::new(domain::APPS, kani::any(), kani::any());
    assert!(!a.matches(addr) || !b.matches(addr));
}
#[kani::proof]
fn exact_address_matches_all_port_bits() {
    let service = kani::any();
    let port = kani::any();
    let route = Route::port(service, port);
    let addr = Address::new(kani::any(), kani::any(), kani::any());
    assert_eq!(
        route.matches(addr),
        addr == Address::new(domain::APPS, service, port)
    );
}
#[kani::proof]
#[kani::unwind(4)]
fn full_queue_preserves_oldest() {
    let routes = [Route::service(service::AFE)];
    let mut storage = [0; apr::HEADER];
    let mut slots = [Slot::new(&mut storage)];
    let mut e = Endpoint::new(&routes, &mut slots);
    let header = Header::adsp(service::AFE, 0, 0, kani::any(), kani::any());
    let bytes = kani::any::<[u8; apr::HEADER]>();
    assert!(e.push(header, &bytes));
    assert!(!e.push(header, &[0; apr::HEADER]));
    assert!(e.pop(&mut [0; 2]).is_err());
    assert_eq!(e.peek(), Some((header, apr::HEADER)));
    let mut out = [0; apr::HEADER];
    assert_eq!(e.pop(&mut out), Ok(Some(apr::HEADER)));
    let index = kani::any::<usize>();
    kani::assume(index < apr::HEADER);
    assert_eq!(out[index], bytes[index]);
    assert_eq!(e.pending(), 0);
    assert!(e.peek().is_none());
}
