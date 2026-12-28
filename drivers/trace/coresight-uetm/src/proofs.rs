//! Record decoding and window bounds.
use crate::{Kind, Place, Unit, wire::RECORD};

fn unit() -> Option<Unit> {
    let raw: [u8; RECORD] = kani::any();
    Unit::parse(kani::any(), &raw)
}
/// Every register of an accepted unit lies in its window.
#[kani::proof]
fn registers_fit() {
    if let Some(u) = unit()
        && u.check().is_ok()
    {
        assert!(u.kind.words() <= 54);
        assert!(u.kind.words() * 8 <= u.size as usize);
        assert!(u.base.checked_add(u64::from(u.size)).is_some());
    }
}
/// No record serves two nodes.
#[kani::proof]
fn one_node_per_record() {
    let place = || match kani::any::<u8>() % 3 {
        0 => Place::Core {
            cluster: kani::any(),
            core: kani::any(),
        },
        1 => Place::Uncore(kani::any()),
        _ => Place::Matrix(kani::any()),
    };
    let (a, b) = (place(), place());
    if let Some(u) = unit()
        && u.is_at(a)
        && u.is_at(b)
    {
        assert_eq!(a, b);
        assert_eq!(matches!(a, Place::Core { .. }), u.kind == Kind::Core);
    }
}
