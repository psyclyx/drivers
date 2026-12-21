//! SMC32 monitor boundary, register restrictions and failures.
mod common;
use common::*;
use exynos_dp::{Error, Fault, Invalid, Monitor, integrity::Protected};
use smccc_model::Model;

const LINK: u64 = 0x0030_0000;
fn ok(m: &mut Model, data: u32) {
    let upper = u64::from(u32::MAX) << 32;
    m.replies
        .push_back(Ok([upper, upper | u64::from(data), 0, 0, 0, 0, 0, 0]));
}

#[test]
fn control_read_modify_write_and_rgb_capture() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut m = Model::default();
    for data in [
        0x100,
        0,
        0x20,
        0,
        0x111,
        0,
        0x21,
        0,
        0x1_3456,
        0x2_4567,
        u32::MAX,
        0x111,
        0,
        0x21,
        0,
    ] {
        ok(&mut m, data);
    }
    let mut p = Protected::new(&mut m, LINK).unwrap();
    c.enable_crc(&mut p, true).unwrap();
    c.reset_crc(&mut p).unwrap();
    assert_eq!(c.crc(&mut p).unwrap(), [0x3456, 0x4567, 0xffff]);
    c.enable_crc(&mut p, false).unwrap();
    let frame = |off, write, v| [0x8200_2070, LINK + off, write, v, 0, 0, 0, 0];
    assert_eq!(
        m.calls,
        [
            frame(0x58e0, 0, 0),
            frame(0x58e0, 1, 0x111),
            frame(0x550c, 0, 0),
            frame(0x550c, 1, 0x21),
            frame(0x58e0, 0, 0),
            frame(0x58e0, 1, 0x2111),
            frame(0x550c, 0, 0),
            frame(0x550c, 1, 0x27),
            frame(0x5500, 0, 0),
            frame(0x5504, 0, 0),
            frame(0x5508, 0, 0),
            frame(0x58e0, 0, 0),
            frame(0x58e0, 1, 0x100),
            frame(0x550c, 0, 0),
            frame(0x550c, 1, 0x20),
        ]
    );
    clean(&s, &mut c);
}

#[test]
fn invalid_addresses_never_reach_firmware() {
    let mut m = Model::default();
    for base in [1, u64::from(u32::MAX) - 0x58df, 1 << 32, u64::MAX] {
        assert!(matches!(
            Protected::new(&mut m, base),
            Err(Error::Invalid(Invalid::CrcAddress))
        ));
    }
    let mut p = Protected::new(&mut m, LINK).unwrap();
    for off in [0, 0x54fc, 0x5501, 0x5510, 0x58e4, usize::MAX] {
        assert_eq!(p.read(off), None);
        assert!(!p.write(off, 3));
    }
    for off in [0x5500, 0x5504, 0x5508] {
        assert!(!p.write(off, 4));
        assert_eq!(p.failure(), Invalid::CrcAddress.into());
    }
    assert_eq!(m.calls.len(), 0);
}

#[test]
fn partial_denial_and_lost_conduit() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut m = Model::default();
    for stop in 0..4 {
        for _ in 0..stop {
            ok(&mut m, 0);
        }
        m.status(1);
        let before = m.calls.len();
        let mut p = Protected::new(&mut m, LINK).unwrap();
        assert_eq!(c.enable_crc(&mut p, true), Err(Fault::Monitor.into()));
        assert_eq!(m.calls.len(), before + stop + 1);
    }
    m.replies.push_back(Err(hw::Kind::Timeout));
    let mut p = Protected::new(&mut m, LINK).unwrap();
    assert_eq!(c.crc(&mut p), Err(Fault::Conduit(hw::Kind::Timeout).into()));
    m.vanish();
    let mut p = Protected::new(&mut m, LINK).unwrap();
    assert_eq!(c.reset_crc(&mut p), Err(Error::Gone));
    assert_eq!(c.crc(&mut p), Err(Error::Gone));
    clean(&s, &mut c);
}
