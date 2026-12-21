//! Exhaustive field, offset and polarity checks.
use crate::{Line, Trim, Write};
use hw::Reg;

#[kani::proof]
fn trim_field() {
    let raw: u32 = kani::any();
    let shift: u8 = kani::any();
    let width: u8 = kani::any();
    let old: u8 = kani::any();
    let trim = Trim::from_efuse(raw, shift, width);
    assert_eq!(
        trim.is_some(),
        width > 0 && width <= 4 && u16::from(width) + u16::from(shift) <= 32
    );
    if let Some(trim) = trim {
        let result = trim.apply(old);
        assert_eq!(result & 15, old & 15);
        assert!(width <= 4 && shift < 32);
        assert_eq!(u32::from(result >> 4), (raw >> shift) % (1u32 << width));
    }
}

#[kani::proof]
fn tuning_window() {
    let offset: usize = kani::any();
    let valid = Write::new(Reg::new(offset), kani::any()).valid();
    assert_eq!(
        valid,
        offset <= 1020 && offset % 4 == 0 && offset != 0x1a0 && offset != 0x2a0
    );
}

#[kani::proof]
fn wake_only_on_change() {
    let s: u8 = kani::any();
    let observed: u8 = kani::any();
    kani::assume(s < 3 && observed < 4);
    let line = match s {
        0 => Line::Idle,
        1 => Line::FullOrHighSpeed,
        _ => Line::LowSpeed,
    };
    let word = line.wake_mask() as u8;
    assert_eq!(word & 3, 3);
    let dp = observed & 1 == (word >> 3) & 1;
    let dm = observed & 2 == (word >> 3) & 2;
    assert_eq!(dp || dm, s != observed);
}
