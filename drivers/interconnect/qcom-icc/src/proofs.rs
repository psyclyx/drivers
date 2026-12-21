use crate::{Id, holi::NODES};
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
#[kani::proof]
fn minimum_display_clock() {
    let average = u32::from(kani::any::<u16>());
    let peak = u32::from(kani::any::<u16>());
    let traffic = crate::Bandwidth::kbps(average, peak);
    let rate = crate::vote::rate(traffic, 142, 1, 32);
    let demand = (average * 1420).max(peak * 1000);
    assert!(rate * 32 >= demand);
    assert!(rate == 0 || (rate - 1) * 32 < demand);
}
