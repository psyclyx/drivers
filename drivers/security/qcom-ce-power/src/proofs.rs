//! Bounded checks for vote ownership and ordering.
use crate::{Client, Clock, Clocks, Config, Line, Order, Vote, plan::HOST};
use clock::Demand;

#[kani::proof]
fn client_slots() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let left = Client::new(a);
    assert_eq!(left.is_some(), a < 32);
    if let Some(c) = left {
        assert_eq!(c.slot(), a);
        assert_eq!(Client::new(b) == left, a == b);
    }
}
fn order() -> Order {
    match kani::any::<u8>() {
        0 => Order::BusFirst,
        1 => Order::Host,
        _ => Order::Secure,
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn resource_order() {
    let profile = order();
    let on: bool = kani::any();
    let mut seen = 0;
    for line in profile.sequence(on) {
        assert_eq!(seen & line.bit(), 0);
        seen |= line.bit();
    }
    assert_eq!(seen, 31);
    if profile != Order::Secure {
        let i = usize::from(kani::any::<u8>());
        kani::assume(i < 5);
        assert_eq!(profile.sequence(true)[i], profile.sequence(false)[4 - i]);
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn alias_rate_and_scope() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let x: u64 = kani::any();
    let y: u64 = kani::any();
    let cfg = Config::host(Clocks {
        source: Some(Clock::rate(a, x)),
        core: Some(Clock::rate(b, y)),
        interface: None,
        bus: None,
    });
    assert_eq!(cfg.mask().is_ok(), x != 0 && y != 0);
    let s = cfg.step(Line::Core, true).unwrap();
    let hz = if a == b { x.max(y) } else { y };
    assert_eq!(s.vote, Vote::Clock(Clock::rate(b, hz)));
    assert_eq!(s.aliases, if a == b { 3 } else { 2 });
}
#[kani::proof]
#[kani::unwind(7)]
fn aliases_release_last() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let cfg = Config::secure(Clocks::branches(Clock::gate(a), b, b));
    let mask = cfg.mask().unwrap();
    let first = cfg.next(mask, false).unwrap();
    assert_eq!(
        first.vote,
        Vote::Clock(Clock {
            id: a,
            demand: Demand::Off
        })
    );
    let pending = mask & !first.aliases;
    if a == b {
        assert_eq!(first.line, Line::Bus);
        assert_eq!(pending, 0);
    } else {
        assert_eq!(first.line, Line::Core);
        let last = cfg.next(pending, false).unwrap();
        assert_eq!(last.line, Line::Bus);
        assert_eq!(last.aliases, pending);
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn remaining_decreases() {
    let profile = order();
    let mut cfg = Config::host(Clocks::branches(Clock::gate(0u8), 1, 2));
    cfg.order = profile;
    if profile != Order::Secure {
        cfg.clocks.source = Some(Clock::gate(3));
    }
    let pending = kani::any::<u8>() & cfg.mask().unwrap();
    let on: bool = kani::any();
    if pending == 0 {
        assert!(cfg.next(pending, on).is_none());
    } else {
        let next = cfg.next(pending, on).unwrap();
        assert_eq!(next.aliases, next.line.bit());
        assert!(pending & !next.aliases < pending);
        if let Vote::Path(bw) = next.vote {
            assert_eq!(bw == HOST, on);
        }
    }
}
