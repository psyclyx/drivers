//! READ CAPACITY (10) and (16) parameter data (SBC-3 5.15.2, 5.16.2), as
//! `sd_read_capacity`/`read_capacity_10`/`read_capacity_16` read them.

use pure_hw::ByteSource;

/// READ CAPACITY (10) data: 8 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ReadCapacity10 {
    /// RETURNED LOGICAL BLOCK ADDRESS: the last LBA (0xffff_ffff means
    /// "use READ CAPACITY (16)", `read_capacity_10` returns `-EOVERFLOW`).
    pub last_lba: u32,
    /// LOGICAL BLOCK LENGTH IN BYTES.
    pub block_len: u32,
}

impl ReadCapacity10 {
    /// Size in bytes.
    pub const SIZE: usize = 8;

    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        if buf.len() < Self::SIZE {
            return None;
        }
        Some(Self {
            last_lba: u32::from_be_bytes(buf.array_at(0)),
            block_len: u32::from_be_bytes(buf.array_at(4)),
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; 8];
        b[..4].copy_from_slice(&self.last_lba.to_be_bytes());
        b[4..].copy_from_slice(&self.block_len.to_be_bytes());
        b
    }
    /// Does Linux fall back to READ CAPACITY (16)? (`read_capacity_10`:
    /// `lba == 0xffffffff` → `-EOVERFLOW`.)
    #[inline]
    #[must_use]
    pub const fn needs_16(&self) -> bool {
        self.last_lba == 0xffff_ffff
    }
}

/// READ CAPACITY (16) data: 32 bytes (Linux `RC16_LEN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ReadCapacity16 {
    /// RETURNED LOGICAL BLOCK ADDRESS: the last LBA.
    pub last_lba: u64,
    /// LOGICAL BLOCK LENGTH IN BYTES.
    pub block_len: u32,
    /// PROTECTION TYPE (byte 12 bits 3:1) when PROT_EN (bit 0) is set.
    pub protection: Option<u8>,
    /// LOGICAL BLOCKS PER PHYSICAL BLOCK EXPONENT (byte 13 bits 3:0).
    pub lbs_per_pbs_exp: u8,
    /// LOWEST ALIGNED LOGICAL BLOCK ADDRESS (bytes 14..16 bits 13:0).
    pub lowest_aligned: u16,
    /// LBPME: logical block provisioning management enabled (byte 14 bit 7).
    pub lbpme: bool,
    /// LBPRZ: unmapped blocks read as zero (byte 14 bit 6).
    pub lbprz: bool,
}

impl ReadCapacity16 {
    /// Size in bytes.
    pub const SIZE: usize = 32;

    /// Decode (needs the first 16 bytes; `sd` checks for 12).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        if buf.len() < 16 {
            return None;
        }
        let b12 = buf.u8_at(12);
        let b14 = buf.u8_at(14);
        Some(Self {
            last_lba: u64::from_be_bytes(buf.array_at(0)),
            block_len: u32::from_be_bytes(buf.array_at(8)),
            protection: if b12 & 1 != 0 {
                Some((b12 >> 1) & 0x7)
            } else {
                None
            },
            lbs_per_pbs_exp: buf.u8_at(13) & 0xf,
            lowest_aligned: u16::from_be_bytes([b14 & 0x3f, buf.u8_at(15)]),
            lbpme: b14 & 0x80 != 0,
            lbprz: b14 & 0x40 != 0,
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; 32];
        b[..8].copy_from_slice(&self.last_lba.to_be_bytes());
        b[8..12].copy_from_slice(&self.block_len.to_be_bytes());
        if let Some(p) = self.protection {
            b[12] = 1 | ((p & 7) << 1);
        }
        b[13] = self.lbs_per_pbs_exp & 0xf;
        let la = (self.lowest_aligned & 0x3fff).to_be_bytes();
        b[14] = la[0] | ((self.lbpme as u8) << 7) | ((self.lbprz as u8) << 6);
        b[15] = la[1];
        b
    }
}

/// What both forms agree on, after `sd_read_capacity`'s fix-ups.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Capacity {
    /// Number of logical blocks.
    pub blocks: u64,
    /// Block length in bytes.
    pub block_len: u32,
}

impl Capacity {
    /// From a READ CAPACITY reply: `last_lba + 1` blocks. `fix_capacity`
    /// is usb-storage's `US_FL_FIX_CAPACITY` ("READ CAPACITY response too
    /// big": the device reports the block count, not the last LBA, so one
    /// is subtracted); `heuristics` is `US_FL_CAPACITY_HEURISTICS`
    /// (`sd_read_capacity`: an odd `last_lba` means the same off-by-one).
    #[must_use]
    pub const fn from_last_lba(
        last_lba: u64,
        block_len: u32,
        fix_capacity: bool,
        heuristics: bool,
    ) -> Self {
        let mut last = last_lba;
        if fix_capacity || (heuristics && last & 1 != 0) {
            last = last.saturating_sub(1);
        }
        Self {
            blocks: last.saturating_add(1),
            block_len,
        }
    }
    /// Is the block length one `sd` accepts (`sd_read_capacity`: 512, 1024,
    /// 2048 or 4096; everything else is "unsupported sector size")?
    #[must_use]
    pub const fn block_len_supported(&self) -> bool {
        matches!(self.block_len, 512 | 1024 | 2048 | 4096)
    }
    /// Total bytes.
    #[must_use]
    pub const fn bytes(&self) -> u64 {
        self.blocks.saturating_mul(self.block_len as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn rc10_roundtrip(lba: u32, len: u32) {
            let r = ReadCapacity10 { last_lba: lba, block_len: len };
            prop_assert_eq!(ReadCapacity10::parse(&r.to_bytes()), Some(r));
            prop_assert_eq!(r.needs_16(), lba == u32::MAX);
        }
        #[test]
        fn rc16_roundtrip(lba: u64, len: u32, prot in proptest::option::of(0u8..8), exp in 0u8..16, la in 0u16..0x4000, me: bool, rz: bool) {
            let r = ReadCapacity16 { last_lba: lba, block_len: len, protection: prot, lbs_per_pbs_exp: exp, lowest_aligned: la, lbpme: me, lbprz: rz };
            prop_assert_eq!(ReadCapacity16::parse(&r.to_bytes()), Some(r));
        }
        #[test]
        fn capacity_fixups(lba: u64, fix: bool, heur: bool) {
            let c = Capacity::from_last_lba(lba, 512, fix, heur);
            let expect = if fix || (heur && lba % 2 == 1) { lba.saturating_sub(1).saturating_add(1) } else { lba.saturating_add(1) };
            prop_assert_eq!(c.blocks, expect);
        }
    }

    #[test]
    fn supported_lengths() {
        assert!(
            Capacity {
                blocks: 1,
                block_len: 4096
            }
            .block_len_supported()
        );
        assert!(
            !Capacity {
                blocks: 1,
                block_len: 520
            }
            .block_len_supported()
        );
        assert_eq!(ReadCapacity16::parse(&[0u8; 12]), None);
        assert_eq!(Capacity::from_last_lba(7, 512, false, true).blocks, 7);
        assert_eq!(
            Capacity::from_last_lba(7, 512, false, false).bytes(),
            8 * 512
        );
    }
}
