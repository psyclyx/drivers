//! Register topology and wrapping arithmetic.
use crate::{Inputs, Target, ctrl::extend_cycles};
#[kani::proof]
fn voting_slots_are_distinct() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    if let (Some(t), Some(other)) = (Target::binding(a), Target::binding(b)) {
        let ra = t.register().unwrap();
        assert!(ra.offset < 0x3000 && ra.offset & 3 == 0);
        assert_eq!(ra == other.register().unwrap(), a == b);
    }
}
#[kani::proof]
fn cycles_preserve_low_word() {
    let total: u64 = kani::any();
    let delta: u32 = kani::any();
    let actual = total.wrapping_add(u64::from(delta));
    assert_eq!(extend_cycles(total, actual as u32), actual);
}
#[kani::proof]
fn rate_sources() {
    let inputs = Inputs {
        xo: kani::any(),
        alternate: kani::any(),
    };
    let word: u32 = kani::any();
    let l3: bool = kani::any();
    let hz = inputs.rate(word, l3);
    assert!(hz < 1_u64 << 40);
    if word >> 30 == 0 {
        assert_eq!(hz, u64::from(inputs.alternate / 2));
    }
}
