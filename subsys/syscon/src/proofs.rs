#[kani::proof]
fn register_bounds() {
    let bytes: usize = kani::any();
    let offset: usize = kani::any();
    let ok = crate::contains(bytes, hw::Reg::new(offset));
    assert_eq!(
        ok,
        offset & 3 == 0 && offset.checked_add(4).is_some_and(|n| n <= bytes)
    );
}
#[kani::proof]
fn field_ownership() {
    let old: u32 = kani::any();
    let value: u32 = kani::any();
    let mask: u32 = kani::any();
    let changed = crate::merge(old, mask, value);
    assert_eq!(changed & mask, value & mask);
    assert_eq!(changed & !mask, old & !mask);
    assert_eq!(changed, crate::merge(changed, mask, value));
}
