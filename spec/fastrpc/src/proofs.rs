//! Wire invariants.
use crate::{Class, Context, Domain, Layout, MAX_SEQUENCE, Page, Protocol, Scalars, Space};
fn protocol() -> Protocol {
    match kani::any::<u8>() {
        0 => Protocol::Downstream,
        1 => Protocol::Modern,
        _ => Protocol::Mainline,
    }
}
#[kani::proof]
fn scalars() {
    let s = Scalars(kani::any());
    let rebuilt = Scalars::new(
        s.get(Scalars::ATTRIBUTES) as u8,
        s.get(Scalars::METHOD) as u8,
        s.get(Scalars::INPUTS) as u8,
        s.get(Scalars::OUTPUTS) as u8,
        s.get(Scalars::INPUT_HANDLES) as u8,
        s.get(Scalars::OUTPUT_HANDLES) as u8,
    );
    assert_eq!(Ok(s), rebuilt);
    assert!(s.count() <= 540);
}
#[kani::proof]
fn table_regions() {
    let s = Scalars(kani::any());
    let l = Layout::new(protocol(), s);
    let index: usize = kani::any();
    if let Some(offsets) = l.offsets(index) {
        let n = s.count();
        assert!(index < n);
        assert_eq!(s.class(index).unwrap().handle(), index >= s.buffers());
        assert!(offsets.argument + 16 <= n * 16);
        assert!(offsets.list >= n * 16 && offsets.list + 8 <= n * 24);
        assert!(offsets.page >= n * 24 && offsets.page + 16 <= l.releases());
    } else {
        assert!(index >= s.count());
    }
    assert!(l.inline() >= l.metadata() && l.inline().is_multiple_of(128));
    assert!(l.metadata() <= 22084);
}
#[kani::proof]
fn ordered_buffers() {
    let s = Scalars(kani::any());
    let i: usize = kani::any();
    if i < s.get(Scalars::INPUTS) as usize {
        assert_eq!(s.class(i), Some(Class::Input));
    }
    if i >= s.get(Scalars::INPUTS) as usize && i < s.buffers() {
        assert_eq!(s.class(i), Some(Class::Output));
    }
}
#[kani::proof]
fn context_slot() {
    let p = protocol();
    let n: u64 = kani::any();
    let slot: u16 = kani::any();
    let a: bool = kani::any();
    if let Ok(c) = Context::new(p, n, slot, Domain::User, a) {
        assert_eq!(c.slot(p), slot);
        assert_eq!(c.sequence(), n);
        assert_eq!(c.asynchronous(), a);
        assert_eq!(c.domain(), Ok(Domain::User));
        assert!(slot < p.slots() && n > 0 && n <= MAX_SEQUENCE);
        assert!(c.validate(p).is_ok());
        assert!(c.matches(Context::from_raw(c.raw() & !3)));
    }
}
#[kani::proof]
fn stale_context() {
    let first = Context::from_raw(kani::any());
    let other = Context::from_raw(kani::any());
    if first.matches(other) {
        assert_eq!(first.sequence(), other.sequence());
        assert_eq!(first.raw() >> 2, other.raw() >> 2);
    }
}
#[kani::proof]
fn page_span() {
    if let Ok(p) = Page::new(kani::any(), kani::any()) {
        let start: u64 = kani::any();
        let count: u64 = kani::any();
        if let Ok(span) = p.span(start, count) {
            assert!(count > 0 && start + count <= p.size());
            assert!(span.address() >= p.address() && span.end() <= p.end());
            assert!(span.address() <= p.address() + start);
            assert!(span.end() >= p.address() + start + count);
            assert!(span.address().is_multiple_of(4096) && span.size().is_multiple_of(4096));
        }
    }
}
#[kani::proof]
fn bank() {
    let n: u8 = kani::any();
    let space = Space::Bank(n);
    let addr: u64 = kani::any();
    let size: u64 = kani::any();
    if let Ok(p) = space.region(addr, size) {
        assert!(n < 16);
        assert!(addr + size <= 1u64 << 32);
        assert_eq!(p.address() >> 32, u64::from(n));
        assert_eq!(space.untag(p), Ok(addr));
    }
}
#[kani::proof]
fn wide_bank() {
    let n: u8 = kani::any();
    let (addr, size): (u64, u64) = (kani::any(), kani::any());
    if let Ok(p) = Space::Wide(n).region(addr, size) {
        assert_eq!(p.address() >> 56, u64::from(n));
        assert_eq!((p.end() - 1) >> 56, u64::from(n));
        assert_eq!(Space::Wide(n).untag(p), Ok(addr));
    }
}
