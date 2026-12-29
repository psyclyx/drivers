//! Address classes and bounds of an adversarial table.
use crate::{Accelerator, Db, ENTRY, HEADER, MAGIC, Name, accelerator, aux::Levels, same_resource};
#[kani::proof]
fn matching_is_an_equivalence() {
    let (a, b): (u32, u32) = (kani::any(), kani::any());
    // The slave field is three bits wide with a zero above it.
    kani::assume(a < 0x8_0000 && b < 0x8_0000);
    assert!(same_resource(a, a));
    assert_eq!(same_resource(a, b), same_resource(b, a));
    if same_resource(a, b) {
        assert_eq!(accelerator(a), accelerator(b));
        assert!(a == b || accelerator(a) == Some(Accelerator::Vrm) && a & !0xf == b & !0xf);
    }
}
/// Whatever the firmware wrote, no lookup reads outside the mapping.
#[kani::proof]
#[kani::unwind(33)]
fn entries_stay_inside() {
    const N: usize = HEADER + ENTRY + 8;
    let mut b = [0u8; N];
    b[4..8].copy_from_slice(&MAGIC);
    let head: [u8; 16] = kani::any();
    b[8..24].copy_from_slice(&head);
    let body: [u8; ENTRY + 8] = kani::any();
    b[HEADER..].copy_from_slice(&body);
    let db = Db::new(&b).unwrap();
    if let Some(s) = db.slave(0) {
        if let Some(e) = db.entry(s, kani::any()) {
            assert!(e.addr != 0);
            assert!(e.is_empty() || e.aux + e.len() <= N);
            let mut out = [0; 4];
            assert!(db.read(&e, &mut out) <= 4);
        }
    }
}
/// A name has one to eight bytes.
#[kani::proof]
#[kani::unwind(10)]
fn names() {
    let raw: [u8; 9] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 9);
    // Known to be a string without a run of the UTF-8 check, which is slow.
    let Some(ascii) = raw.as_ascii() else { return };
    let name = Name::new(ascii[..n].as_str());
    assert_eq!(name.is_some(), n > 0 && n <= 8);
}
#[kani::proof]
#[kani::unwind(6)]
fn levels_round_up() {
    let v: [u16; 4] = kani::any();
    let want: u16 = kani::any();
    if let Some(l) = Levels::new(&v) {
        match l.at_least(want) {
            Some(i) => {
                assert!(i <= l.top() && l.corners()[usize::from(i)] >= want);
                assert!(i == 0 || l.corners()[usize::from(i) - 1] < want);
            }
            None => assert!(l.corners()[usize::from(l.top())] < want),
        }
    }
}
