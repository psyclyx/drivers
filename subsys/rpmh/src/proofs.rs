use crate::bcm::{COMMIT, MAX, VALID, Vote};
/// A packed vote never exceeds its fields, and small votes survive.
#[kani::proof]
fn bandwidth() {
    let v = Vote {
        x: kani::any(),
        y: kani::any(),
    };
    let commit: bool = kani::any();
    let d = v.encode(commit);
    assert_eq!(d & COMMIT != 0, commit);
    assert_eq!(d & VALID != 0, v != Vote::default());
    assert_eq!(d & !(COMMIT | VALID) & !0x0fff_ffff, 0);
    let back = Vote::decode(d);
    assert_eq!(back.x, v.x.min(u64::from(MAX)));
    assert_eq!(back.y, v.y.min(u64::from(MAX)));
    assert_eq!(v.arbitrated(), d | COMMIT | VALID);
}
