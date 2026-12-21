//! Properties of bounded inventory and transaction identity.
#[kani::proof]
fn byte_membership() {
    let mut bits = crate::bits::Bits::default();
    let a = kani::any::<u8>();
    let b = kani::any::<u8>();
    assert!(bits.insert(a));
    assert!(bits.contains(a));
    assert_eq!(bits.contains(b), a == b);
    bits.remove(b);
    assert_eq!(bits.contains(a), a != b);
}
#[kani::proof]
fn deferred_token_and_operation() {
    use crate::{Key, pending::Tracker};
    let id = kani::any::<u16>();
    let token = kani::any::<Option<u32>>();
    let other = kani::any::<u16>();
    let candidate = kani::any::<Option<u32>>();
    let key = Key::new(id, token);
    let mut pending = Tracker::default();
    pending.start(key);
    let hit = pending.complete(Key::new(other, candidate), 0);
    assert_eq!(hit, id == other && token == candidate);
    assert_eq!(pending.pending.is_some(), !hit);
    assert_eq!(pending.outcome.is_some(), hit);
    assert_eq!(pending.complete(key, 0), !hit);
    assert!(!pending.complete(key, 0));
}
