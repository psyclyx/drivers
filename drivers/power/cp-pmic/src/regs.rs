//! Sixteen-bit addresses in the modem PMIC. Values are bytes.
//! linux: cp_pmic.c pmic_rd_range and pmic_wr_range.
/// Register is in the read window.
pub const fn readable(register: u16) -> bool {
    matches!(register, 0x030e..=0x067d)
}
/// Register belongs to the warm-reset write window.
pub const fn writable(register: u16) -> bool {
    matches!(register, 0x0675..=0x067d)
}
