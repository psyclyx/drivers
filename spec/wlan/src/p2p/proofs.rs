//! Bounded owner election and global operating-class selection.
use super::{choose, slot};

#[kani::proof]
fn election() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let t: bool = kani::any();
    kani::assume(a <= 15 && b <= 15);
    let b_wins = choose(b, (a << 1) | u8::from(t));
    let a_wins = choose(a, (b << 1) | u8::from(!t));
    if a == 15 && b == 15 {
        assert!(a_wins.is_err() && b_wins.is_err());
    } else {
        assert_eq!(a_wins, Ok(a > b || (a == b && t)));
        assert_eq!(b_wins, Ok(!a_wins.unwrap()));
    }
}

#[kani::proof]
fn operating_channels() {
    let (a, b): (u8, u8) = kani::any();
    let (c, d): (u8, u8) = kani::any();
    if let Some(i) = slot(a, b) {
        assert!(i < 64);
        if slot(c, d) == Some(i) {
            assert!(a == c && b == d);
        }
    }
}
