//! Shared control and data size properties.
use crate::{Combined, Config, Format, Mode, Part, Width, wire};
use coresight::TraceId;
#[kani::proof]
#[kani::unwind(5)]
fn control() {
    let id: u8 = kani::any();
    if let Some(id) = TraceId::new(id) {
        let mut c = Config::new(id);
        let old: u32 = kani::any();
        c.mode = Mode(kani::any::<u32>() & 0x0010_003c);
        let v = c.control(old).unwrap();
        assert_eq!(v >> 6 & 127, u32::from(id.get()));
        assert_eq!(v >> 13 & 127, 0);
        assert_eq!(v & 0xffe0_0003, old & 0xffe0_0003);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn element() {
    let old: u32 = kani::any();
    let wide: bool = kani::any();
    let f = Format {
        dsb: Some(if wide { Width::Bits64 } else { Width::Bits32 }),
        cmb: Combined::Bits32,
        ..Format::DEFAULT
    };
    let v = f.control(old, true);
    assert_eq!(v & 0x100 != 0, wide);
    assert_eq!(v & 0x30, old & 0x30);
    assert_eq!(v & 0xcf, 0x4b);
    assert_eq!(v >> 9, old >> 9);
}
#[kani::proof]
#[kani::unwind(6)]
fn access() {
    let auth: u32 = kani::any();
    let i: u32 = kani::any();
    kani::assume(i < 4);
    if wire::authorized(auth) {
        assert_ne!(auth >> (i * 2) & 3, 2)
    }
}
#[kani::proof]
fn parts() {
    let id: u32 = kani::any();
    match Part::decode(hw::AmbaId(id)) {
        Ok(Part::First) => assert_eq!(id & 0x3_ffff, 0x3_b969),
        Ok(Part::Second) => assert_eq!(id >> 8 & 0xfff, 0xf0f),
        Err(_) => assert!(id & 0x3_ffff != 0x3_b969 && id >> 8 & 0xfff != 0xf0f),
    }
}
#[kani::proof]
fn sizes() {
    let old: u32 = kani::any();
    let on: bool = kani::any();
    let dsb = if kani::any() {
        Some(if kani::any() {
            Width::Bits64
        } else {
            Width::Bits32
        })
    } else {
        None
    };
    let cmb = match kani::any::<u8>() % 3 {
        0 => Combined::Bits8,
        1 => Combined::Bits32,
        _ => Combined::Bits64,
    };
    let v = Format {
        dsb,
        cmb,
        ..Format::DEFAULT
    }
    .sizes(old, on);
    // The hold time and the counter sizes stay as found.
    assert_eq!(v & !0x1c1, old & !0x1c1);
    assert_eq!(v & 1 != 0, on);
    assert_eq!(v >> 8 & 1 != 0, dsb == Some(Width::Bits64));
    assert_eq!(v >> 6 & 3, cmb as u32);
}
