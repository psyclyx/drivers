use crate::{Pin, wire};
use gpio::Bias;
#[kani::proof]
fn address() {
    let n: u8 = kani::any();
    if let Ok(p) = Pin::new(n) {
        let a = 0x10_0000 + usize::from(p.number()) * 4096;
        assert!(a + 16 <= 0x19_c000);
        if let Some((idx, mask)) = p.wake() {
            assert!(idx < 7 && mask.is_power_of_two() && mask <= 0x8000);
        }
    } else {
        assert!(n >= 156 || matches!(n, 13..=16 | 45 | 46 | 56 | 57));
    }
}
#[kani::proof]
fn fields() {
    let old: u32 = kani::any();
    let n: u8 = kani::any();
    let value = wire::config(old, n, Bias::Up, kani::any(), false);
    assert_eq!(value & 3, 3);
    assert_eq!((value >> 2) & 15, u32::from(n & 15));
    assert_eq!(value & !0x13ff, old & !0x13ff);
    if let Some(d) = wire::drive(n) {
        assert_eq!((d + 1) * 2, u32::from(n));
    }
}

#[kani::proof]
fn partial() {
    let old: u32 = kani::any();
    let mux: Option<u8> = kani::any();
    let oe: Option<bool> = kani::any();
    let strength: Option<u32> = kani::any();
    let pull = kani::any::<bool>();
    let v = wire::patch(old, mux, pull.then_some(Bias::Up), strength, oe);
    assert_eq!(v & !0x13ff, old & !0x13ff);
    assert_eq!(v & 3, if pull { 3 } else { old & 3 });
    assert_eq!(
        (v >> 2) & 15,
        mux.map_or((old >> 2) & 15, |x| u32::from(x & 15))
    );
    assert_eq!((v >> 6) & 7, strength.unwrap_or(old >> 6) & 7);
    assert_eq!(v & (1 << 9) != 0, oe.unwrap_or(old & (1 << 9) != 0));
    assert_eq!(
        v & (1 << 12) != 0,
        old & (1 << 12) != 0 || (mux.is_some() && old & (1 << 11) != 0)
    );
}
