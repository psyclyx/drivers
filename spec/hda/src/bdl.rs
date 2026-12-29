//! The Buffer Descriptor List entry (HDA 1.0a §3.6.3; Linux `setup_bdle()`
//! in `sound/hda/core/stream.c`, `hda_setup_bdle()` and `struct
//! sof_intel_dsp_bdl` in `sound/soc/sof/intel/hda-stream.c`).
//!
//! Sixteen bytes: a 64-bit buffer address (128-byte aligned), a 32-bit
//! length in bytes, and a flags dword whose bit 0 is Interrupt On
//! Completion. The list itself must be 128-byte aligned (`SD_BDLPL` low
//! bits are reserved) and holds at most 256 entries (`LVI` is 8 bits).
//!
//! How a driver splits its buffer into entries is the driver's: periods
//! and segments for a PCM stream (`halos-hda`'s `build_bdl`), two halves
//! for a code-loader stream (`halos-sof`'s `cl_plan`).

/// Bytes per entry (`sizeof(struct sof_intel_dsp_bdl)`).
pub const BDL_ENTRY_SIZE: usize = 16;
/// Required alignment of the list and of every buffer address (§3.6.2).
pub const BDL_ALIGN: u64 = 128;
/// Flags bit 0: interrupt on completion.
pub const BDL_IOC: u32 = 0x01;
/// Entries one list can hold: `SD_LVI` is eight bits.
pub const BDL_MAX_ENTRIES: usize = 256;

/// One buffer descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct BdlEntry {
    /// Bus address of the buffer.
    pub addr: u64,
    /// Length in bytes.
    pub len: u32,
    /// Interrupt when the controller finishes this buffer.
    pub ioc: bool,
}

impl BdlEntry {
    /// An entry.
    #[inline]
    #[must_use]
    pub const fn new(addr: u64, len: u32, ioc: bool) -> Self {
        Self { addr, len, ioc }
    }
    /// Encode as the controller reads it (`bdl[0..4]` = address low, high,
    /// length, flags, all little-endian).
    #[inline]
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; BDL_ENTRY_SIZE] {
        let lo = (self.addr as u32).to_le_bytes();
        let hi = ((self.addr >> 32) as u32).to_le_bytes();
        let len = self.len.to_le_bytes();
        let fl = (self.ioc as u32).to_le_bytes();
        [
            lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2], hi[3], len[0], len[1], len[2], len[3],
            fl[0], fl[1], fl[2], fl[3],
        ]
    }
    /// Decode an entry (the device side). Flag bits other than IOC are
    /// ignored.
    #[inline]
    #[must_use]
    pub const fn from_le_bytes(b: [u8; BDL_ENTRY_SIZE]) -> Self {
        let lo = u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as u64;
        let hi = u32::from_le_bytes([b[4], b[5], b[6], b[7]]) as u64;
        Self {
            addr: lo | (hi << 32),
            len: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            ioc: u32::from_le_bytes([b[12], b[13], b[14], b[15]]) & BDL_IOC != 0,
        }
    }
    /// Does the buffer start on [`BDL_ALIGN`]?
    #[inline]
    #[must_use]
    pub const fn aligned(self) -> bool {
        self.addr.is_multiple_of(BDL_ALIGN)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_entry() {
        let e = BdlEntry::new(0x1_2345_6780, 9, true);
        assert_eq!(BdlEntry::from_le_bytes(e.to_le_bytes()), e);
        assert_eq!(
            e.to_le_bytes(),
            [0x80, 0x67, 0x45, 0x23, 1, 0, 0, 0, 9, 0, 0, 0, 1, 0, 0, 0]
        );
        assert!(e.aligned());
        assert!(!BdlEntry::new(0x1002, 1, false).aligned());
        // Flag bits other than IOC are reserved and ignored.
        let mut b = e.to_le_bytes();
        b[12] = 0xfe;
        assert!(!BdlEntry::from_le_bytes(b).ioc);
    }

    proptest! {
        #[test]
        fn roundtrip(addr: u64, len: u32, ioc: bool) {
            let e = BdlEntry::new(addr, len, ioc);
            let b = e.to_le_bytes();
            prop_assert_eq!(BdlEntry::from_le_bytes(b), e);
            prop_assert_eq!(&b[0..8], &addr.to_le_bytes()[..]);
            prop_assert_eq!(&b[8..12], &len.to_le_bytes()[..]);
            prop_assert_eq!(b[12], u8::from(ioc));
        }
    }
}
