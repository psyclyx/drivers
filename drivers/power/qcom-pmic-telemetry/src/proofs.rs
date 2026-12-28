//! Record bounds.
use crate::{
    panel::{self, FIRST, LAST},
    power::{CONFIG_LEN, Config},
};
/// Any timer the firmware can hold gives a period without overflow.
#[kani::proof]
#[kani::unwind(25)]
fn timer() {
    let mut raw = [0; CONFIG_LEN];
    let head: [u8; 8] = kani::any();
    raw[..8].copy_from_slice(&head);
    if let Ok(config) = Config::decode(&raw) {
        assert!(config.period_ns >= 31_250);
        assert!(config.scale_uw >= 400 && config.scale_uw <= 51_200);
    } else {
        assert!(head[4] == 0 && head[5] == 0 || head[7] > 15);
    }
}
/// A sample range never leaves its page.
#[kani::proof]
fn samples() {
    let page: usize = kani::any();
    let position: u8 = kani::any();
    if let Ok(count) = panel::count(page, position) {
        assert!(count >= 1 && usize::from(FIRST[page]) + count - 1 <= usize::from(LAST));
    } else {
        assert!(page > 2 || position < FIRST[page] || position > LAST);
    }
}
