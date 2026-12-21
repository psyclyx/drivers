//! Arm MPIDR_EL1 affinity encoding.
//!
//! Interrupt routing and power management use the same four affinity
//! bytes. Preserve Aff3 above the reserved and attribute bits. Accept a
//! raw register sample with [Cpu::from_mpidr] or validate a firmware
//! target identifier with [Cpu::from_affinity].
//! linux: arch/arm64/include/asm/cputype.h.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
/// MPIDR_HWID_BITMASK.
pub const HWID: u64 = 0x00ff_00ff_ffff;
/// `MPIDR_AFFINITY_LEVEL(mpidr, level)`: Aff0..Aff2 at bits 0, 8, 16 and
/// Aff3 at bit 32.
#[must_use]
pub const fn mpidr_level(mpidr: u64, level: u32) -> u64 {
    let shift = match level {
        0 => 0,
        1 => 8,
        2 => 16,
        _ => 32,
    };
    (mpidr >> shift) & 0xff
}

/// A processing element identified by its four affinity fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Cpu(u64);
impl Cpu {
    /// Strip flags and reserved bits from MPIDR_EL1.
    #[inline]
    #[must_use]
    pub const fn from_mpidr(value: u64) -> Self {
        Self(value & HWID)
    }
    /// Validate an already encoded target affinity.
    #[inline]
    #[must_use]
    pub const fn from_affinity(value: u64) -> Option<Self> {
        if value & !HWID == 0 {
            Some(Self(value))
        } else {
            None
        }
    }
    /// Compose from Aff0, Aff1, Aff2 and Aff3, in that order.
    #[inline]
    #[must_use]
    pub const fn new(levels: [u8; 4]) -> Self {
        let [a, b, c, d] = levels;
        Self(a as u64 | (b as u64) << 8 | (c as u64) << 16 | (d as u64) << 32)
    }
    /// MPIDR_EL1 layout with only the affinity fields retained.
    #[inline]
    #[must_use]
    pub const fn affinity(self) -> u64 {
        self.0
    }
    /// Aff0 through Aff3.
    #[inline]
    #[must_use]
    pub const fn levels(self) -> [u8; 4] {
        [
            mpidr_level(self.0, 0) as u8,
            mpidr_level(self.0, 1) as u8,
            mpidr_level(self.0, 2) as u8,
            mpidr_level(self.0, 3) as u8,
        ]
    }
    /// All four affinities as adjacent bytes, Aff0 least significant.
    #[inline]
    #[must_use]
    pub const fn packed(self) -> u32 {
        u32::from_le_bytes(self.levels())
    }
    /// Identity of the group containing this CPU at the given level.
    /// Zero identifies only this CPU. Three retains only Aff3.
    #[inline]
    #[must_use]
    pub const fn group(self, level: u8) -> Option<u64> {
        let keep = match level {
            0 => HWID,
            1 => 0x00ff_00ff_ff00,
            2 => 0x00ff_00ff_0000,
            3 => 0x00ff_0000_0000,
            _ => return None,
        };
        Some(self.0 & keep)
    }
}
