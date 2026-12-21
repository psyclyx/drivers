//! MIDR_EL1 processor identity. linux: arm64/include/asm/cputype.h.
use crate::Register;
/// Main ID register.
pub const MIDR_EL1: Register = Register::s3(0, 0, 0, 0).unwrap();
/// Implementer, bits 31:24.
#[must_use]
pub const fn implementer(midr: u32) -> u32 {
    midr >> 24
}
/// Variant, bits 23:20.
#[must_use]
pub const fn variant(midr: u32) -> u32 {
    (midr >> 20) & 0xf
}
/// Part number, bits 15:4.
#[must_use]
pub const fn partnum(midr: u32) -> u32 {
    (midr >> 4) & 0xfff
}
/// Revision, bits 3:0.
#[must_use]
pub const fn revision(midr: u32) -> u32 {
    midr & 0xf
}
