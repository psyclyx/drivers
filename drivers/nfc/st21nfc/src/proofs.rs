use crate::wire::{Power, idle};
use nci::Tag;
#[kani::proof]
fn leading() {
    let a: [u8; 3] = kani::any();
    let n = idle(a);
    assert!(n <= 3);
    if n < 3 {
        assert_ne!(a[n], 126);
    }
    if n > 0 {
        assert_eq!(a[n - 1], 126);
    }
}
#[kani::proof]
fn power() {
    let payload: u16 = kani::any();
    assert_eq!(Power::Idle.event(Tag::Command(payload)), Power::Idle);
    if Power::Active.event(Tag::Notification(payload)) == Power::Reader {
        assert_eq!(payload, 0xf05);
    }
}
#[kani::proof]
fn clock_control() {
    use crate::clock::{Route, Status};
    let route = if kani::any() {
        Route::Direct
    } else {
        Route::External
    };
    let old = kani::any();
    let on = kani::any();
    let word = syscon::merge(old, route.mask(), if on { route.mask() } else { 0 });
    assert_eq!(Status::decode(word).enabled(route), on);
    match route {
        Route::Direct => assert_eq!(word & !1, old & !1),
        Route::External => assert_eq!(word & !(1 << 16), old & !(1 << 16)),
    }
}
