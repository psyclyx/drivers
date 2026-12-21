//! Shared control and data size properties.
use crate::{Combined, Config, Format, Mode, Width, wire};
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
