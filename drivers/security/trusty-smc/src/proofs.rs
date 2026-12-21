//! Wire, fragmentation, range and scheduler invariants.
use crate::{Config, ffa, shared, wire::Call};
use hw::{BusAddr, Segment};
use trusty::{PAGE, Request, Transfer};
#[kani::proof]
fn transfer_size() {
    let count: u32 = kani::any();
    let len = 64 + u64::from(count) * 16;
    assert_eq!(
        ffa::size(count).map(u64::from),
        if count != 0 && len <= u64::from(u32::MAX) {
            Some(len)
        } else {
            None
        }
    );
}
#[kani::proof]
fn fragment_respects_page() {
    let total: u32 = kani::any();
    let offset: u32 = kani::any();
    if let Some(n) = ffa::fragment(total, offset) {
        assert!(n > 0 && n <= PAGE);
        assert_eq!(n % 16, 0);
        assert!(offset + n <= total);
        assert!(n == PAGE || offset + n == total);
        assert!(offset > 0 || n >= 80);
    }
}
#[kani::proof]
fn region() {
    let seg = Segment::new(BusAddr(kani::any()), kani::any());
    if ffa::valid(seg) {
        assert!(seg.end() > seg.addr.0);
        assert_eq!(seg.addr.0 & 4095, 0);
        assert_eq!(seg.end() & 4095, 0);
    }
}
#[kani::proof]
fn pte() {
    let p: u64 = kani::any();
    let ro: bool = kani::any();
    let seg = Segment::new(BusAddr(p), 4096);
    if let Ok(id) = Config::LINUX.legacy(
        seg,
        Transfer {
            read_only: ro,
            ..Transfer::SHARED
        },
    ) {
        assert_eq!(id.0 >> 48, 255);
        assert_eq!(id.compat(3).0, p);
        assert_eq!(id.0 & 0xfff, if ro { 0x783 } else { 0x703 });
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn kick_abi() {
    let api: u32 = kani::any();
    let dev: u32 = kani::any();
    let ring: u32 = kani::any();
    let entry = Call::request(api, Request::kick(dev, ring));
    let args = entry.frame();
    assert_eq!(entry.concurrent(), api >= 3);
    if api >= 3 {
        assert_eq!(args[0], 0x3c00_0003);
        assert_eq!(args[1], 0x3200_0019);
    } else {
        assert_eq!(args[0], 0x3200_0018);
        assert_eq!(args[3], 0);
    }
    let base = if api >= 3 { 2 } else { 1 };
    assert_eq!(args[base], u64::from(dev));
    assert_eq!(args[base + 1], u64::from(ring));
    assert_eq!(args[4], 0);
    assert_eq!(args[7], 0);
}
#[kani::proof]
fn levels() {
    let nice: i8 = kani::any();
    let p = shared::priority(nice);
    assert!(p >= 1 && p <= 3);
    assert_eq!(shared::priority(shared::nice(p)), p);
}
#[kani::proof]
fn wrap() {
    let alloc: u32 = kani::any();
    let get: u32 = kani::any();
    let size: u32 = kani::any();
    let first = shared::Cursor { get }.overrun(alloc, size);
    if let Some(index) = first {
        assert_eq!(alloc.wrapping_sub(index), size);
        assert!(alloc.wrapping_sub(get) > size)
    } else {
        assert!(alloc.wrapping_sub(get) <= size)
    }
}
