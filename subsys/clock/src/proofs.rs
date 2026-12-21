use crate::Demand;
fn demand() -> Demand {
    match kani::any::<u8>() {
        0 => Demand::Off,
        1 => Demand::Gate,
        _ => Demand::Rate(kani::any()),
    }
}
#[kani::proof]
fn merge() {
    let a = demand();
    let b = demand();
    let c = demand();
    assert_eq!(a.merge(b), b.merge(a));
    assert_eq!(a.merge(b).merge(c), a.merge(b.merge(c)));
    assert_eq!(a.merge(Demand::Off), a);
    assert_eq!(a.merge(a), a);
    if a.valid() && b.valid() {
        assert!(a.merge(b).valid())
    }
}

#[kani::proof]
fn cap() {
    use crate::Ceiling;
    let get = || {
        if kani::any() {
            Ceiling::Unbounded
        } else {
            Ceiling::Rate(kani::any())
        }
    };
    let (a, b, c) = (get(), get(), get());
    assert_eq!(a.merge(b), b.merge(a));
    assert_eq!(a.merge(b).merge(c), a.merge(b.merge(c)));
    assert_eq!(a.merge(a), a);
    assert_eq!(a.merge(Ceiling::Unbounded), a);
    if a.valid() && b.valid() {
        assert!(a.merge(b).valid());
    }
    if let (Ceiling::Rate(x), Ceiling::Rate(y)) = (a, b) {
        assert_eq!(a.merge(b), Ceiling::Rate(x.min(y)));
    }
}

#[kani::proof]
fn paired() {
    use crate::Ceiling;
    let old: [u32; 2] = kani::any();
    let new: [u32; 2] = kani::any();
    let [first, second] = crate::pair::order(old, new);
    assert!(first < 2 && second < 2 && first != second);
    assert_eq!(first == 0, new[0] >= old[0]);
    let khz = new[first];
    assert_eq!(
        Ceiling::from_khz(khz),
        if khz == 0 {
            Ceiling::Unbounded
        } else {
            Ceiling::Rate(u64::from(khz) * 1000)
        }
    );
    assert_eq!(
        Demand::from_khz(khz),
        if khz == 0 {
            Demand::Off
        } else {
            Demand::Rate(u64::from(khz) * 1000)
        }
    );
}
