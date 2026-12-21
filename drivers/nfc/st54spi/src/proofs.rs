//! Directional counts and signal availability.
use crate::{Counts, Power, Signal};
#[kani::proof]
fn count() {
    let c = Counts {
        tx: kani::any(),
        rx: kani::any(),
        total: kani::any(),
    };
    let tx: usize = kani::any();
    let rx: usize = kani::any();
    let limit: usize = kani::any();
    if let Some(sum) = c.add(tx, rx, limit) {
        assert!(sum.tx <= limit && sum.rx <= limit && sum.total <= i32::MAX as usize);
        assert_eq!(sum.tx - c.tx, tx);
        assert_eq!(sum.rx - c.rx, rx);
        assert_eq!(sum.total - c.total, tx.max(rx));
        assert!(tx == 0 || rx == 0 || tx == rx);
        assert!(sum.total > c.total);
    }
}
#[kani::proof]
fn pins() {
    let mode = match kani::any::<u8>() {
        0 => Power::External,
        1 => Power::St54Jse,
        2 => Power::St54J,
        3 => Power::St54L,
        _ => Power::St54LEnable,
    };
    if mode.has(Signal::Enable) {
        assert!(mode.switched());
    }
    if mode.switched() {
        assert!(mode.has(Signal::Reset));
    }
    assert_eq!(mode.has(Signal::Reset), mode != Power::External);
}
