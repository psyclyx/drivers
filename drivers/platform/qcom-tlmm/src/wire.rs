//! Holi GPIO_CFG and interrupt fields.
use gpio::{Bias, Trigger};
/// Bias field.
pub const fn pull(bias: Bias) -> u32 {
    match bias {
        Bias::None => 0,
        Bias::Down => 1,
        Bias::Up => 3,
    }
}
/// Drive field in 2 mA steps.
pub const fn drive(ma: u8) -> Option<u32> {
    if ma < 2 || ma > 16 || ma & 1 != 0 {
        None
    } else {
        Some((ma as u32 / 2) - 1)
    }
}
/// Program fields and select extended GPIO if present.
pub const fn config(old: u32, mux: u8, bias: Bias, strength: u32, oe: bool) -> u32 {
    patch(old, Some(mux), Some(bias), Some(strength), Some(oe))
}
/// Change just the selected GPIO_CFG fields. Selecting the mux enables
/// extended GPIO when present. Electrical settings alone leave it alone.
pub const fn patch(
    mut old: u32,
    mux: Option<u8>,
    bias: Option<Bias>,
    strength: Option<u32>,
    oe: Option<bool>,
) -> u32 {
    if let Some(x) = mux {
        let egpio = (old & (1 << 11)) << 1;
        old = (old & !(15 << 2)) | (((x as u32) & 15) << 2) | egpio;
    }
    if let Some(on) = oe {
        old = (old & !(1 << 9)) | ((on as u32) << 9);
    }
    if let Some(drive) = strength {
        old = (old & !(7 << 6)) | ((drive & 7) << 6);
    }
    if let Some(pull_mode) = bias {
        old = (old & !3) | pull(pull_mode);
    }
    old
}
/// Route to KPSS, enable raw status, leave masked until stale state is clear.
pub const fn interrupt(old: u32, t: Trigger) -> u32 {
    let sense = match t {
        Trigger::Low => 0,
        Trigger::High => 2,
        Trigger::Rising => 6,
        Trigger::Falling => 10,
        Trigger::Both => 14,
    };
    (old & !255) | 0x70 | sense
}
