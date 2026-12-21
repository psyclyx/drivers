//! Proofs for the CPU register mapping and exception scope.
use crate::{Caps, Context, Filter, Match, Range, Scope, regs};

#[kani::proof]
fn register_mapping() {
    let off: usize = kani::any();
    if let Some(r) = regs::system(off) {
        let v = usize::from(r.encoding());
        assert_eq!(v & 0xf800, 0x8800);
        let index = (v & 0x380) | ((v & 7) << 4) | ((v >> 3) & 15);
        assert_eq!(index * 4, off);
    } else {
        assert!(off >= 4096 || off % 4 != 0);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn byte_mask() {
    let c = Context {
        value: kani::any(),
        ignore: kani::any(),
    };
    let i: u8 = kani::any();
    kani::assume(i < 8);
    let expected = if c.ignore & (1 << i) == 0 {
        (c.value >> (8 * i)) as u8
    } else {
        0
    };
    assert_eq!((c.masked() >> (8 * i)) as u8, expected);
}
#[kani::proof]
#[kani::unwind(5)]
fn range_validity() {
    let item = Range {
        start: kani::any(),
        end: kani::any(),
        context: Match::Both(kani::any()),
        exclude: kani::any(),
    };
    let (contexts, vmids, pairs): (usize, usize, u8) = kani::any();
    let Match::Both(index) = item.context else {
        unreachable!()
    };
    let input = [item];
    let selected = Filter::Ranges(&input).selection(pairs, contexts, vmids);
    if let Ok(value) = selected {
        assert!(item.end > item.start && (item.end | item.start) & 1 == 0);
        assert!(
            pairs > 0 && index < 8 && usize::from(index) < contexts && usize::from(index) < vmids
        );
        assert_eq!(value.ranges, if item.exclude { 1 << 16 } else { 1 });
        assert!(value.started && value.points == 0);
    }
}
#[kani::proof]
#[kani::unwind(14)]
fn exception_scope() {
    let mut id = [0u32; 6];
    id[3] = kani::any();
    let c = Caps::decode(regs::ETMV4, id, 0, false).unwrap();
    let scope = if kani::any() {
        Scope::User
    } else if kani::any() {
        Scope::Kernel
    } else {
        Scope::Both
    };
    let v = scope.exclude(c);
    assert_eq!(u32::from(v & 15), id[3] >> 16 & 15);
    assert_ne!(v & 64, 0);
    assert_eq!(u64::from(!(v >> 4) & 3), scope.enables());
}
