//! Receiver and repeater DPCD layouts.
use dp::hdcp::{Capabilities, Status, Topology, Version, legacy, modern};
use proptest::prelude::*;
#[test]
fn version_and_capability_must_agree() {
    assert!(Capabilities::legacy(3).capable && Capabilities::legacy(3).repeater);
    for v in [[1, 0, 3], [2, 1, 1], [3, 0, 2]] {
        assert!(!Capabilities::modern(v).capable);
    }
    let c = Capabilities::modern([2, 0, 3]);
    assert!(c.capable && c.repeater);
    assert_eq!(modern::CERT_RX + 522, modern::RRX);
    assert_eq!(modern::RRX + 8, modern::RX_CAPS);
    assert_eq!(
        modern::RECEIVER_ID_LIST + modern::MAX_LIST as u32,
        modern::V
    );
}
#[test]
fn topology_and_selector_boundaries() {
    let b = Topology::parse(Version::V13, [0x7f, 3]);
    assert_eq!((b.count(), b.depth(), b.bytes()), (127, 3, 635));
    assert!(!b.overflow());
    let r = Topology::parse(Version::V22, [0x05, 0xf0]);
    assert_eq!((r.count(), r.depth(), r.bytes()), (31, 2, 155));
    assert!(!r.overflow() && !r.older_downstream());
    for v in [0x80, 0x800] {
        assert!(Topology::parse(Version::V13, u16::to_le_bytes(v)).overflow());
    }
    for v in [4, 8] {
        assert!(Topology::parse(Version::V22, [0, v]).overflow());
    }
    assert!(Topology::parse(Version::V22, [0, 3]).older_downstream());
    assert!(legacy::well_formed([0xaa; 5]));
    assert!(!legacy::well_formed([0x88; 5]));
}
proptest! {
    #[test]
    fn shared_and_version_specific_bits(raw in any::<u8>()){
        let b=Status{version:Version::V13,raw};
        let r=Status{version:Version::V22,raw};
        prop_assert_eq!(b.ready(),r.ready());
        prop_assert_eq!(b.reauthenticate(),r.reauthenticate());
        prop_assert_eq!(b.failed(),r.pairing());
        prop_assert_eq!(r.failed(),raw&16!=0);
        prop_assert_eq!(b.r_prime(),r.h_prime());
        prop_assert!(!b.pairing()&&!b.h_prime()&&!r.r_prime());
    }
}
