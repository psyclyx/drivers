use crate::{Id, holi::NODES};
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
#[kani::proof]
fn bindings() {
    let id: u16 = kani::any();
    if let Ok(key) = Id::from_binding(id) {
        assert_eq!(key.binding(), id);
        assert!(usize::from(key.0) < NODES.len());
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn client_slot_batch_is_disjoint() {
    let slots: usize = kani::any();
    let keys: [usize; 3] = kani::any();
    let [a, b, c] = keys;
    let valid = crate::vote::check_clients(slots, keys.len(), |i| keys[i]).is_ok();
    assert_eq!(
        valid,
        a < slots && b < slots && c < slots && a != b && a != c && b != c
    );
}

/// At a 32-byte display port, fractional rates must still satisfy the
/// traffic floor. This range includes all remainders at the kHz boundary.
/// The factor of 1.42 is proved by itself in [`display_factor_is_exact`].
#[kani::proof]
#[kani::stub(u128::div_ceil, factor_then_port)]
fn minimum_display_clock() {
    let average = u32::from(kani::any::<u16>());
    AVERAGE.store(average, Relaxed);
    let peak = u32::from(kani::any::<u16>());
    let traffic = crate::Bandwidth::kbps(average, peak);
    let rate = crate::vote::rate(traffic, 142, 1, 32);
    let demand = (average * 1420).max(peak * 1000);
    assert!(rate * 32 >= demand);
    assert!(rate == 0 || (rate - 1) * 32 < demand);
}

/// 142 percent of a number of kilobits has no fraction to round.
#[kani::proof]
fn display_factor_is_exact() {
    let average = u32::from(kani::any::<u16>());
    assert_eq!(scaled(average).div_ceil(100), u128::from(average) * 1420);
}

fn scaled(kbps: u32) -> u128 {
    u128::from(kbps) * 1000 * 142
}
// The average of the only call, for the stub.
static AVERAGE: AtomicU32 = AtomicU32::new(0);
// Both divisions of `rate`. The first is what `display_factor_is_exact`
// proves, and only for that. The second is by a power of two and easy.
fn factor_then_port(n: u128, d: u128) -> u128 {
    if d == 100 {
        let average = AVERAGE.load(Relaxed);
        assert_eq!(n, scaled(average));
        return u128::from(average) * 1420;
    }
    assert_eq!(d, 32);
    n / d + u128::from(n % d != 0)
}
