//! Card Identification (CID) and the bit extractor every card register
//! decoder uses (Linux `unstuff_bits()` in `drivers/mmc/core/core.h`,
//! `mmc_decode_cid` in `sd.c` and `mmc.c`).
//!
//! The 128-bit registers arrive as four response words in Linux's
//! `cmd->resp[]` order ([`Response::words`](super::Response)): word 0
//! holds bits 127:96. Field positions are the spec's bit numbers.

/// Linux `unstuff_bits(resp, start, size)`: bits `start + size - 1 .. start`
/// of a 128-bit register held as four words, most significant first.
/// `size` is 1..=32.
#[inline]
#[must_use]
pub const fn unstuff_bits(resp: &[u32; 4], start: u32, size: u32) -> u32 {
    let mask: u32 = if size < 32 {
        (1u32 << size) - 1
    } else {
        u32::MAX
    };
    let off = (3 - start / 32) as usize;
    let shft = start & 31;
    let mut res = resp[off] >> shft;
    if size + shft > 32 {
        res |= resp[off - 1] << ((32 - shft) % 32);
    }
    res & mask
}

/// Inverse of [`unstuff_bits`] for models and tests: set bits
/// `start + size - 1 .. start` of `resp` to `value`.
pub const fn stuff_bits(resp: &mut [u32; 4], start: u32, size: u32, value: u32) {
    let mask: u32 = if size < 32 {
        (1u32 << size) - 1
    } else {
        u32::MAX
    };
    let value = value & mask;
    let off = (3 - start / 32) as usize;
    let shft = start & 31;
    resp[off] = (resp[off] & !(mask << shft)) | (value << shft);
    if size + shft > 32 {
        let hi_shift = 32 - shft;
        let hi_mask = mask >> hi_shift;
        resp[off - 1] = (resp[off - 1] & !hi_mask) | (value >> hi_shift);
    }
}

/// A decoded CID (`struct mmc_cid`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Cid {
    /// Manufacturer id (`manfid`): 8 bits on SD and MMC v2+, 24 on MMC v1.
    pub manfid: u32,
    /// OEM/application id (`oemid`), SD and MMC v2+.
    pub oemid: u16,
    /// Product name, space-trimmed, NUL padded (`prod_name`; 5 chars on SD,
    /// 6 on MMC v2+, 7 on MMC v1).
    pub prod_name: [u8; 8],
    /// Product revision (`prv`), MMC v2+.
    pub prv: u8,
    /// Hardware revision (`hwrev`), SD and MMC v1.
    pub hwrev: u8,
    /// Firmware revision (`fwrev`), SD and MMC v1.
    pub fwrev: u8,
    /// Serial number (`serial`).
    pub serial: u32,
    /// Manufacturing year (`year`, already offset: 2000 + n on SD, 1997 + n on MMC).
    pub year: u16,
    /// Manufacturing month (`month`).
    pub month: u8,
}

impl Cid {
    /// `mmc_decode_cid` (sd.c): the SD layout.
    #[must_use]
    pub const fn decode_sd(resp: &[u32; 4]) -> Self {
        let mut name = [0u8; 8];
        name[0] = unstuff_bits(resp, 96, 8) as u8;
        name[1] = unstuff_bits(resp, 88, 8) as u8;
        name[2] = unstuff_bits(resp, 80, 8) as u8;
        name[3] = unstuff_bits(resp, 72, 8) as u8;
        name[4] = unstuff_bits(resp, 64, 8) as u8;
        Self {
            manfid: unstuff_bits(resp, 120, 8),
            oemid: unstuff_bits(resp, 104, 16) as u16,
            prod_name: trim(name),
            prv: 0,
            hwrev: unstuff_bits(resp, 60, 4) as u8,
            fwrev: unstuff_bits(resp, 56, 4) as u8,
            serial: unstuff_bits(resp, 24, 32),
            year: unstuff_bits(resp, 12, 8) as u16 + 2000,
            month: unstuff_bits(resp, 8, 4) as u8,
        }
    }

    /// `mmc_decode_cid` (mmc.c): the MMC layout, selected by the CSD's
    /// `SPEC_VERS` (`mmca_vsn`). `None` for an unknown version ("card has
    /// unknown MMCA version").
    #[must_use]
    pub const fn decode_mmc(resp: &[u32; 4], mmca_vsn: u8) -> Option<Self> {
        let mut name = [0u8; 8];
        match mmca_vsn {
            0 | 1 => {
                name[0] = unstuff_bits(resp, 96, 8) as u8;
                name[1] = unstuff_bits(resp, 88, 8) as u8;
                name[2] = unstuff_bits(resp, 80, 8) as u8;
                name[3] = unstuff_bits(resp, 72, 8) as u8;
                name[4] = unstuff_bits(resp, 64, 8) as u8;
                name[5] = unstuff_bits(resp, 56, 8) as u8;
                name[6] = unstuff_bits(resp, 48, 8) as u8;
                Some(Self {
                    manfid: unstuff_bits(resp, 104, 24),
                    oemid: 0,
                    prod_name: trim(name),
                    prv: 0,
                    hwrev: unstuff_bits(resp, 44, 4) as u8,
                    fwrev: unstuff_bits(resp, 40, 4) as u8,
                    serial: unstuff_bits(resp, 16, 24),
                    year: unstuff_bits(resp, 8, 4) as u16 + 1997,
                    month: unstuff_bits(resp, 12, 4) as u8,
                })
            }
            2..=4 => {
                name[0] = unstuff_bits(resp, 96, 8) as u8;
                name[1] = unstuff_bits(resp, 88, 8) as u8;
                name[2] = unstuff_bits(resp, 80, 8) as u8;
                name[3] = unstuff_bits(resp, 72, 8) as u8;
                name[4] = unstuff_bits(resp, 64, 8) as u8;
                name[5] = unstuff_bits(resp, 56, 8) as u8;
                Some(Self {
                    manfid: unstuff_bits(resp, 120, 8),
                    oemid: unstuff_bits(resp, 104, 16) as u16,
                    prod_name: trim(name),
                    prv: unstuff_bits(resp, 48, 8) as u8,
                    hwrev: 0,
                    fwrev: 0,
                    serial: unstuff_bits(resp, 16, 32),
                    year: unstuff_bits(resp, 8, 4) as u16 + 1997,
                    month: unstuff_bits(resp, 12, 4) as u8,
                })
            }
            _ => None,
        }
    }

    /// The product name as text (invalid UTF-8 becomes `"?"`).
    #[must_use]
    pub fn name(&self) -> &str {
        let end = self
            .prod_name
            .iter()
            .position(|b| *b == 0)
            .unwrap_or(self.prod_name.len());
        core::str::from_utf8(&self.prod_name[..end]).unwrap_or("?")
    }
}

/// `strim`: drop trailing (and leading) whitespace, keep NUL padding.
const fn trim(name: [u8; 8]) -> [u8; 8] {
    let mut end = 8;
    while end > 0 && (name[end - 1] == 0 || name[end - 1] == b' ') {
        end -= 1;
    }
    let mut start = 0;
    while start < end && name[start] == b' ' {
        start += 1;
    }
    let mut out = [0u8; 8];
    let mut i = 0;
    while start + i < end {
        out[i] = name[start + i];
        i += 1;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn unstuff_examples() {
        let resp = [0x0011_2233u32, 0x4455_6677, 0x8899_aabb, 0xccdd_eeff];
        assert_eq!(unstuff_bits(&resp, 120, 8), 0x00);
        assert_eq!(unstuff_bits(&resp, 112, 8), 0x11);
        assert_eq!(unstuff_bits(&resp, 0, 8), 0xff);
        assert_eq!(unstuff_bits(&resp, 24, 32), 0x99aa_bbcc);
        assert_eq!(unstuff_bits(&resp, 96, 32), 0x0011_2233);
        assert_eq!(unstuff_bits(&resp, 100, 4), 0x3);
        assert_eq!(unstuff_bits(&resp, 62, 12), 0x9de); // bits 73..62: low 10 of word 1, top 2 of word 2
    }

    #[test]
    fn sd_cid_example() {
        // SanDisk 8 GB card CID: 03 53 44 53 55 30 38 47 80 c1 93 6a 2a 00 bc 00
        let mut r = [0u32; 4];
        stuff_bits(&mut r, 120, 8, 0x03);
        stuff_bits(&mut r, 104, 16, 0x5344);
        for (i, c) in b"SU08G".iter().enumerate() {
            stuff_bits(&mut r, 96 - 8 * i as u32, 8, u32::from(*c));
        }
        stuff_bits(&mut r, 60, 4, 8);
        stuff_bits(&mut r, 56, 4, 0);
        stuff_bits(&mut r, 24, 32, 0xc193_6a2a);
        stuff_bits(&mut r, 12, 8, 0x0b);
        stuff_bits(&mut r, 8, 4, 0xc);
        let cid = Cid::decode_sd(&r);
        assert_eq!(cid.manfid, 3);
        assert_eq!(cid.oemid, 0x5344);
        assert_eq!(cid.name(), "SU08G");
        assert_eq!(cid.hwrev, 8);
        assert_eq!(cid.serial, 0xc193_6a2a);
        assert_eq!((cid.year, cid.month), (2011, 12));
        let mmc = Cid::decode_mmc(&r, 4).unwrap();
        assert_eq!(mmc.manfid, 3);
        assert_eq!(
            mmc.prod_name[5], 0x80,
            "bits 63..56 are the sixth MMC name byte"
        );
        assert_eq!(mmc.name(), "?");
        assert_eq!(mmc.year, 1997 + 0xc);
        assert!(Cid::decode_mmc(&r, 5).is_none());
        let v1 = Cid::decode_mmc(&r, 1).unwrap();
        assert_eq!(v1.manfid, unstuff_bits(&r, 104, 24));
        assert_eq!(trim(*b"  AB    "), *b"AB\0\0\0\0\0\0");
    }

    proptest! {
        #[test]
        fn stuff_then_unstuff(words: [u32; 4], start in 0u32..128, size in 1u32..=32, value: u32) {
            prop_assume!(start + size <= 128);
            let mut r = words;
            stuff_bits(&mut r, start, size, value);
            let mask = if size == 32 { u32::MAX } else { (1 << size) - 1 };
            prop_assert_eq!(unstuff_bits(&r, start, size), value & mask);
            // Bits outside the field are untouched.
            for bit in 0..128u32 {
                if bit < start || bit >= start + size {
                    prop_assert_eq!(unstuff_bits(&r, bit, 1), unstuff_bits(&words, bit, 1));
                }
            }
        }
    }
}
