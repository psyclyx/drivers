use super::*;
fn endpoint() -> Endpoint {
    if kani::any() {
        Endpoint::Controller
    } else {
        Endpoint::Element
    }
}
fn package() -> Package {
    let mut p = Package::new(if kani::any() {
        Domains::Shared
    } else {
        Domains::Separate
    });
    if kani::any() {
        p.claim(Endpoint::Controller).unwrap();
    }
    if kani::any() {
        p.claim(Endpoint::Element).unwrap();
    }
    p
}
#[kani::proof]
fn reset_ownership() {
    let mut p = package();
    let by = endpoint();
    let other = if by == Endpoint::Controller {
        Endpoint::Element
    } else {
        Endpoint::Controller
    };
    let allowed = p.claimed(by) && (!p.claimed(other) || p.domains == Domains::Separate);
    assert_eq!(p.reset(by).is_ok(), allowed);
    if allowed {
        assert_eq!(p.resetting(), Some(by));
        assert!(p.reset(other).is_err());
        assert!(p.claim(other).is_err());
        assert!(p.release(by).is_err());
        assert!(p.route(true).is_err());
        p.reset(by).unwrap().complete();
        assert_eq!(p.resetting(), None);
    }
}
#[kani::proof]
fn route_and_power() {
    let mut p = package();
    if p.route(true).is_ok() {
        assert!(p.powered() && p.claimed(Endpoint::Controller));
        assert!(!p.claimed(Endpoint::Element));
        assert!(p.claim(Endpoint::Element).is_err());
        assert!(p.release(Endpoint::Controller).is_err());
        p.route(false).unwrap();
    }
    if let Ok(retain) = p.release(endpoint()) {
        assert_eq!(retain, p.powered());
    }
}
