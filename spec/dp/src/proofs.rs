//! Header bounds, drive budget and rate fallback.
use crate::{
    Drive, Lanes, Link, Rate,
    aux::{Command, Request},
};

#[kani::proof]
fn drive_is_legal() {
    let v: u8 = kani::any();
    let d = Drive::request(v);
    assert!(d.swing() + d.pre() <= 3);
    assert_eq!(d.swing(), v & 3);
    assert_eq!(Drive::new(d.swing(), d.pre()), Some(d));
    assert_eq!(d.encode() & 3, d.swing());
    assert_eq!((d.encode() >> 3) & 3, d.pre());
}

#[kani::proof]
#[kani::unwind(5)]
fn aux_header_roundtrip() {
    let Ok(cmd) = Command::parse(kani::any()) else {
        return;
    };
    let count: usize = kani::any();
    if let Ok(request) = Request::new(cmd, kani::any(), count) {
        assert!(count <= 16);
        if cmd.native() {
            assert!(count > 0 && request.address() + u32::from(request.count()) <= 0x10_0000)
        }
        let mut dst = [0; 4];
        let size = request.write(&mut dst).unwrap();
        assert_eq!(Request::parse(&dst[..size]), Ok(request));
    }
}

#[kani::proof]
fn lower_decreases() {
    let Ok(lanes) = Lanes::parse(kani::any()) else {
        return;
    };
    let Ok(rate) = Rate::parse(kani::any()) else {
        return;
    };
    let Ok(maximum) = Rate::parse(kani::any()) else {
        return;
    };
    if let Some(next) = Link::new(rate, lanes).lower(maximum) {
        assert!(next.lanes < lanes || (next.lanes == lanes && next.rate < rate));
    } else {
        assert!(rate == Rate::Rbr && lanes == Lanes::One);
    }
}

#[kani::proof]
fn topology_extents() {
    use crate::hdcp::{Topology, Version, legacy, modern};
    let raw: u16 = kani::any();
    let b = Topology::parse(Version::V13, raw.to_le_bytes());
    let r = Topology::parse(Version::V22, raw.to_be_bytes());
    assert_eq!(b.raw(), raw);
    assert_eq!(r.raw(), raw);
    assert!(b.bytes() <= legacy::MAX_LIST);
    assert!(r.bytes() <= modern::MAX_LIST);
    assert!(b.depth() <= 7 && r.depth() <= 7);
    assert_eq!(r.overflow() || r.older_downstream(), raw & 15 != 0);
    assert_eq!(b.overflow(), raw & 0x880 != 0);
}

#[kani::proof]
fn pin_masks_are_legacy_and_directional() {
    use crate::alt::Capability;
    let v: u32 = kani::any();
    let cap = Capability(v);
    let src = cap.source_pins();
    let dst = cap.sink_pins();
    let cable = cap.cable_pins();
    assert_eq!((src | dst | cable) & !0x3c, 0);
    if v & 4 == 0 {
        assert_eq!(src | dst | cable, 0);
    }
    if src != 0 {
        assert!(v & 2 != 0);
    }
    if dst != 0 {
        assert!(v & 1 != 0);
    }
    if v & 3 == 3 {
        assert_eq!(src, Capability(v ^ 64).sink_pins());
        assert_eq!(dst, Capability(v ^ 64).source_pins());
    }
    assert_eq!(cable, Capability(v ^ 64).cable_pins());
}
