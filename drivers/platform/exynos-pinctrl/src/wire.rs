//! Samsung bank fields and interrupt encodings.
use gpio::{Bias, Trigger};
/// Pull encoding shared by PUD and PUD_PDN.
pub const fn pull(bias: Bias) -> u8 {
    match bias {
        Bias::None => 0,
        Bias::Down => 1,
        Bias::Up => 3,
    }
}
/// Exynos EINT sense.
pub const fn sense(t: Trigger) -> u8 {
    match t {
        Trigger::Low => 0,
        Trigger::High => 1,
        Trigger::Falling => 2,
        Trigger::Rising => 3,
        Trigger::Both => 4,
    }
}
/// Replace one four-bit field while retaining all neighboring pads.
pub const fn nibble(old: u32, bit: u8, field: u8) -> u32 {
    let shift = (bit & 7) * 4;
    (old & !(15 << shift)) | (((field & 15) as u32) << shift)
}
/// Decode the one-based bank in SVC. Zero means no pending interrupt.
pub const fn service(v: u32) -> Option<(u8, u8)> {
    let group = ((v >> 3) & 31) as u8;
    if group == 0 {
        None
    } else {
        Some((group - 1, (v & 7) as u8))
    }
}
