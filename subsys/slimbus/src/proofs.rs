//! Bounded channel and element invariants.
use crate::{Element, Elemental, Operation, Space, wire};

#[kani::proof]
fn elemental_address_fields() {
    let m = kani::any();
    let p = kani::any();
    let d = kani::any();
    let i = kani::any();
    let ea = Elemental::new(m, p, d, i);
    assert_eq!(
        (ea.manufacturer(), ea.product(), ea.device(), ea.instance()),
        (m, p, d, i)
    );
}

#[kani::proof]
#[kani::unwind(10)]
fn slice_roundtrip() {
    let code: u16 = kani::any();
    if let Ok(s) = Element::decode(code) {
        assert_eq!(s.code(), code);
        assert_eq!(Element::new(s.offset(), s.bytes()), Ok(s));
        assert!(usize::from(s.offset()) + s.bytes() <= usize::from(wire::END));
    }
}

#[kani::proof]
fn operation_reply() {
    let code: u8 = kani::any();
    if let Ok(op) = Operation::decode(code) {
        assert_eq!(op as u8, code);
        if let Some(reply) = op.reply() {
            assert_eq!(
                reply,
                if op.space() == Space::Value {
                    0x64
                } else {
                    0x24
                }
            );
        } else {
            assert!(op.writes());
        }
    }
}
