//! Protection encoding invariants.
use crate::wire;
#[kani::proof]
fn slots() {
    let gb: u8 = kani::any();
    if let Some(i) = wire::slot(gb) {
        assert!(i < wire::WRITABLE);
        assert_eq!(wire::gigabyte(i), Some(gb));
        assert!(!(4..34).contains(&gb));
    } else {
        assert!((4..34).contains(&gb) || gb >= 64);
    }
}
#[kani::proof]
fn lanes() {
    let word: u32 = kani::any::<u16>().into();
    let start: u32 = kani::any();
    let end: u32 = kani::any();
    let lane = kani::any::<u32>() & 7;
    let mask = wire::lanes(word, start, end);
    let index = 8 * word + lane;
    assert_eq!(
        (mask >> (lane * 4)) & 15,
        if (start..end).contains(&index) { 15 } else { 0 }
    );
}
#[kani::proof]
fn permission() {
    let g = if kani::any() {
        wire::Granule::K4
    } else {
        wire::Granule::K64
    };
    let p = wire::Permission::from_bits(kani::any());
    assert_eq!(wire::extract(p.word(g), kani::any()), p);
    assert_eq!(p.coarse() & 1, 0);
    assert_eq!(g.link() & 1, 1);
}
#[kani::proof]
#[kani::unwind(9)]
fn contexts() {
    let mask: u8 = kani::any();
    let packed = wire::context_word(mask);
    let mut seen = 0_u8;
    for slot in 0..8 {
        let item = (packed >> (slot * 4)) & 15;
        if item != 0 {
            assert!(item & 8 != 0);
            seen |= 1 << (item & 7);
        }
    }
    assert_eq!(mask, seen);
}
