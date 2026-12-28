use crate::{Pin, Soc, wire};
use gpio::{Bias, Trigger};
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

#[kani::proof]
#[kani::unwind(17)]
fn canoe_address() {
    let n: u8 = kani::any();
    match Pin::on(Soc::Canoe, n) {
        Ok(p) => {
            assert!(n < 217 && p.page().end <= 0x1d_9000);
            assert!(p.wake().is_none() && p.mpm().is_none());
            assert!(p.pdc().is_none_or(|irq| (84..=176).contains(&irq)));
        }
        Err(_) => assert!(n >= 217 || matches!(n, 36..=43 | 74 | 119 | 120 | 144..=147)),
    }
}

#[kani::proof]
fn routes() {
    let old: u32 = kani::any();
    let t = match kani::any::<u8>() % 5 {
        0 => Trigger::Low,
        1 => Trigger::High,
        2 => Trigger::Rising,
        3 => Trigger::Falling,
        _ => Trigger::Both,
    };
    let v = wire::route(Soc::Canoe, old, t);
    assert_eq!(v & 1, 0);
    assert_eq!((v >> 8) & 7, 3);
    // The wake gate and its flag belong to somebody else.
    assert_eq!(v & !0x71f, old & !0x71f);
    let h = wire::route(Soc::Holi, old, t);
    assert_eq!((h >> 5) & 7, 3);
    assert_eq!(h & 0x1f, v & 0x1f);
}

#[kani::proof]
fn ownership() {
    let old: u32 = kani::any();
    let v = wire::owner(old, kani::any());
    assert_eq!(v & !wire::EGPIO_ENABLE, old & !wire::EGPIO_ENABLE);
    if old & wire::EGPIO_PRESENT == 0 {
        assert_eq!(v, old);
    }
    assert_eq!(
        wire::owner(wire::owner(old, true), false),
        wire::owner(old, false)
    );
}
