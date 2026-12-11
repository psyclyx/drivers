//! Event Ring Segment Table entries (spec 6.5, figure 6-40; Linux
//! `struct xhci_erst_entry`).

/// One ERST entry: where an event ring segment is and how many TRBs it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ErstEntry {
    /// Ring Segment Base Address, 64-byte aligned (low 6 bits reserved).
    pub base: u64,
    /// Ring Segment Size in TRBs, 16..=4096.
    pub size: u16,
}

impl ErstEntry {
    /// Size of an entry in bytes.
    pub const SIZE: usize = 16;
    /// Smallest legal segment (spec 6.5).
    pub const MIN_SEGMENT_TRBS: u16 = 16;
    /// Largest legal segment (spec 6.5).
    pub const MAX_SEGMENT_TRBS: u16 = 4096;

    /// Encode; the base's low 6 bits are masked off.
    #[inline]
    #[must_use]
    pub fn to_bytes(self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[..8].copy_from_slice(&(self.base & !0x3f).to_le_bytes());
        b[8..12].copy_from_slice(&u32::from(self.size).to_le_bytes());
        b
    }

    /// Decode.
    #[inline]
    #[must_use]
    pub fn from_bytes(b: &[u8; Self::SIZE]) -> Self {
        let base = u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]) & !0x3f;
        let size = u32::from_le_bytes([b[8], b[9], b[10], b[11]]) as u16;
        Self { base, size }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn roundtrip(base: u64, size: u16) {
            let e = ErstEntry { base: base & !0x3f, size };
            prop_assert_eq!(ErstEntry::from_bytes(&e.to_bytes()), e);
        }
    }
}
