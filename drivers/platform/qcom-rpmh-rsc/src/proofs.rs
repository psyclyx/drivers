//! TCS division and slot assignment.
use crate::{
    regs::{Cmd, Layout, Tcs},
    tcs::{Group, Groups, Kind, Slots},
};
const KINDS: [Kind; 5] = [
    Kind::Active,
    Kind::Sleep,
    Kind::Wake,
    Kind::Control,
    Kind::FastPath,
];
/// Groups never share a TCS and stay within 32.
#[kani::proof]
#[kani::unwind(7)]
fn groups_are_disjoint() {
    let mut config = [(Kind::Active, 0); 5];
    for (c, k) in config.iter_mut().zip(KINDS) {
        *c = (k, kani::any());
    }
    let first: u8 = kani::any();
    if let Ok(g) = Groups::new(config, first) {
        let mut seen = 0u32;
        for (k, n) in config {
            let group = g.get(k);
            assert_eq!(group.count, n);
            if k != Kind::Control {
                assert!(u32::from(group.first) + u32::from(n) <= 32);
                assert_eq!(seen & group.mask(), 0);
                seen |= group.mask();
            }
        }
        assert_eq!(seen, g.mask());
    }
}
/// Requests get separate slots of one TCS each.
#[kani::proof]
#[kani::unwind(5)]
fn slots_do_not_overlap() {
    let ncpt: u8 = kani::any();
    let count: u8 = kani::any();
    kani::assume(ncpt >= 1 && ncpt <= 16 && count <= 3);
    let mut s = Slots::new(Group { first: 3, count }, ncpt);
    let mut taken = [0u32; 3];
    for _ in 0..4 {
        let n: u8 = kani::any();
        kani::assume(n >= 1 && n <= 16);
        if let Ok((tcs, at)) = s.place(n) {
            assert!(tcs >= 3 && tcs < 3 + count && at + n <= ncpt);
            let bits = ((1u32 << n) - 1) << at;
            let t = &mut taken[usize::from(tcs - 3)];
            assert_eq!(*t & bits, 0);
            *t |= bits;
        }
    }
}
/// No register of one TCS reaches into the next one.
#[kani::proof]
fn registers_stay_inside() {
    let id: u32 = kani::any();
    let l = Layout::of(id);
    let n: usize = kani::any();
    kani::assume(n < 16);
    let last = l.cmd(Cmd::Response, n).offset;
    assert!(last + 4 <= l.distance + l.tcs(Tcs::Wait).offset);
    assert!(l.cmd(Cmd::Header, n).offset > l.tcs(Tcs::Enable).offset);
    // The camera packs TCSes closer: ten commands fit there.
    if l == Layout::V3 && n < 10 {
        assert!(last + 4 <= 0x150 + l.tcs(Tcs::Wait).offset);
    }
}
