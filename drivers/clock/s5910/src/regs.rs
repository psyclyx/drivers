//! Sixteen-bit SPMI addresses, eight-bit register values.
//! linux: s5910.c s5910_wr_range, s5910_rd_range, s5910_check_lpm_mode.

/// DCXO low-power mode byte.
pub const DCXO_LPM: u16 = 0x020e;
/// Register accepts writes followed by readback.
pub const fn writable(r: u16) -> bool {
    matches!(r,0..=0x0008|0x0190..=0x0194|0x0201|0x0207|0x0209..=0x020e|0x0211..=0x0244|0x0275..=0x029a)
}
/// Register may be read.
pub const fn readable(r: u16) -> bool {
    r == 0x0200 || writable(r)
}
