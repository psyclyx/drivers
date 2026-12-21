//! Table bounds, alignment and flow control.
use crate::{clock::index, io::payload_word, timing::compressed_width};
#[kani::proof]
fn phy_index() {
    let rate: u16 = kani::any();
    match index(rate) {
        Some(n) => {
            assert!(n < 243);
            let limit = n * 10 + 80;
            assert!(limit >= rate as usize && limit - (rate as usize) < 10);
        }
        None => assert!(!(80..=2500).contains(&rate)),
    }
}
#[kani::proof]
fn compression() {
    let width: u16 = kani::any();
    let groups = compressed_width(width);
    assert!(
        groups & 3 == 0 && groups * 3 >= u32::from(width) && groups * 3 - u32::from(width) < 12
    );
}
#[kani::proof]
fn word() {
    let raw: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 4);
    let v = payload_word(&raw[..n]);
    let i: usize = kani::any();
    kani::assume(i < 4);
    assert!(v.to_le_bytes()[i] == if i < n { raw[i] } else { 0 });
}
