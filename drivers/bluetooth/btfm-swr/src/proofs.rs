//! Identity, port assignment and rate rules.
use crate::{Codec, Dai, Params, Variant};

fn variant() -> Variant {
    if kani::any() {
        Variant::Evros
    } else {
        Variant::Ganges
    }
}
fn dai() -> Dai {
    let i: usize = kani::any();
    kani::assume(i < Dai::ALL.len());
    assert_eq!(Dai::ALL[i].index(), i);
    Dai::ALL[i]
}

#[kani::proof]
fn ports_and_targets_are_distinct() {
    let v = variant();
    let (a, b) = (dai(), dai());
    if a != b {
        assert!(a.target() != b.target());
        if let (Some(p), Some(q)) = (v.port(a), v.port(b)) {
            assert!(p != q);
        }
    }
}

#[kani::proof]
fn identities_name_the_same_vendor() {
    let id = variant().id();
    assert_eq!((id.version, id.unique, id.manufacturer), (2, 0, 0x217));
    assert!(id.bytes().is_some());
    assert!(Variant::Evros.id() != Variant::Ganges.id());
}

#[kani::proof]
fn accepted_formats_stay_within_the_link_range() {
    let codec = match kani::any::<u8>() % 4 {
        0 => Codec::Plain,
        1 => Codec::Double,
        2 => Codec::Fixed96,
        _ => Codec::Fixed192,
    };
    let p = Params {
        hz: kani::any(),
        channels: kani::any(),
        codec,
    };
    let d = dai();
    if p.check(d).is_ok() {
        let rate = p.codec.link_rate(p.hz);
        assert!(rate >= 8_000 && rate <= 192_000);
        assert_eq!(p.mask().count_ones(), u32::from(p.channels));
        assert!(p.channels == 1 || d == Dai::Fm);
    }
}
