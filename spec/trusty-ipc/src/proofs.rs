//! Layout invariants.
use crate::{Control, HEADER, Header, MAX_CONTROL, OBJECT, Object, Response};
#[kani::proof]
fn bounds() {
    let bytes: usize = kani::any();
    let count: usize = kani::any();
    if let Some(h) = Header::new(1, 2, bytes, count) {
        assert_eq!(h.payload(), Some(bytes));
        assert_eq!(h.size(), HEADER + bytes + count * OBJECT);
        assert_eq!(h.count as usize, count);
    }
}
#[kani::proof]
#[kani::unwind(17)]
fn header() {
    let h = Header {
        src: kani::any(),
        dst: kani::any(),
        len: kani::any(),
        count: kani::any(),
        flags: kani::any(),
    };
    let out = Header::read(&h.bytes(), h.size());
    assert_eq!(
        out,
        if h.count as usize * OBJECT <= h.len as usize {
            Some(h)
        } else {
            None
        }
    );
}
#[kani::proof]
#[kani::unwind(25)]
fn object() {
    let o = Object {
        id: kani::any(),
        size: kani::any(),
        tag: kani::any(),
    };
    assert_eq!(Object::read(&o.bytes()), o);
}
#[kani::proof]
#[kani::unwind(29)]
fn control() {
    let r = Control::Response(Response {
        target: kani::any(),
        status: kani::any(),
        remote: kani::any(),
        max_size: kani::any(),
        max_count: kani::any(),
    });
    let mut dst = [0; 28];
    assert!(MAX_CONTROL >= dst.len());
    assert_eq!(r.write(&mut dst), Some(28));
    assert_eq!(Control::read(&dst), Some(r));
}
