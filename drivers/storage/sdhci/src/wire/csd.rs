//! Card Specific Data (CSD): SD v1.0 (SDSC), v2.0 (SDHC/SDXC) and MMC
//! (Linux `mmc_decode_csd` in `sd.c` and `mmc.c`, SD Physical Layer §5.3,
//! JESD84 §7.3).

use super::cid::unstuff_bits;

/// `tran_exp[]`: transfer rate unit in bit/s.
pub const TRAN_EXP: [u32; 8] = [10_000, 100_000, 1_000_000, 10_000_000, 0, 0, 0, 0];
/// `tran_mant[]`: transfer rate mantissa × 10.
pub const TRAN_MANT: [u32; 16] = [
    0, 10, 12, 13, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 70, 80,
];
/// `taac_exp[]`: data read access time unit in ns × 10.
pub const TAAC_EXP: [u32; 8] = [1, 10, 100, 1_000, 10_000, 100_000, 1_000_000, 10_000_000];
/// `taac_mant[]`: access time mantissa × 10.
pub const TAAC_MANT: [u32; 16] = TRAN_MANT;

/// `CSD_STRUCT_VER_*`.
pub mod structure {
    /// `CSD_STRUCT_VER_1_0`: SD v1 (SDSC) / MMC system spec 1.0-1.2.
    pub const V1_0: u8 = 0;
    /// `CSD_STRUCT_VER_1_1`: SD v2 (SDHC/SDXC) / MMC 1.4-2.2.
    pub const V1_1: u8 = 1;
    /// `CSD_STRUCT_VER_1_2`: SD v3 (SDUC) / MMC 3.1-4.1.
    pub const V1_2: u8 = 2;
    /// `CSD_STRUCT_EXT_CSD`: version in EXT_CSD.
    pub const EXT_CSD: u8 = 3;
}

/// Card Command Classes (`CCC_*`), bit numbers in `Csd::cmdclass`.
pub mod ccc {
    /// `CCC_BASIC`.
    pub const BASIC: u16 = 1 << 0;
    /// `CCC_BLOCK_READ`.
    pub const BLOCK_READ: u16 = 1 << 2;
    /// `CCC_BLOCK_WRITE`.
    pub const BLOCK_WRITE: u16 = 1 << 4;
    /// `CCC_ERASE`.
    pub const ERASE: u16 = 1 << 5;
    /// `CCC_WRITE_PROT`.
    pub const WRITE_PROT: u16 = 1 << 6;
    /// `CCC_LOCK_CARD`.
    pub const LOCK_CARD: u16 = 1 << 7;
    /// `CCC_APP_SPEC`.
    pub const APP_SPEC: u16 = 1 << 8;
    /// `CCC_SWITCH`.
    pub const SWITCH: u16 = 1 << 10;
}

/// A decoded CSD (`struct mmc_csd` plus the flags Linux sets from it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Csd {
    /// `CSD_STRUCTURE`.
    pub structure: u8,
    /// `SPEC_VERS` (MMC only, `mmca_vsn`).
    pub mmca_vsn: u8,
    /// Card command classes (`cmdclass`).
    pub cmdclass: u16,
    /// Data read access time in clocks (`taac_clks`, NSAC × 100).
    pub taac_clks: u16,
    /// Data read access time in ns (`taac_ns`).
    pub taac_ns: u32,
    /// `C_SIZE` of a v2/v3 SD CSD (`c_size`).
    pub c_size: u32,
    /// Write speed factor exponent (`r2w_factor`).
    pub r2w_factor: u32,
    /// Maximum data transfer rate in bit/s (`max_dtr`).
    pub max_dtr: u32,
    /// Erase size in sectors (`erase_size`).
    pub erase_size: u32,
    /// Write protect group size (`wp_grp_size`, MMC).
    pub wp_grp_size: u32,
    /// Maximum read block length exponent (`read_blkbits`).
    pub read_blkbits: u32,
    /// Maximum write block length exponent (`write_blkbits`).
    pub write_blkbits: u32,
    /// Capacity in units of `1 << read_blkbits` bytes (`capacity`); for
    /// block-addressed cards `read_blkbits == 9` so this is sectors.
    pub capacity: u64,
    /// `READ_BL_PARTIAL`.
    pub read_partial: bool,
    /// `READ_BLK_MISALIGN`.
    pub read_misalign: bool,
    /// `WRITE_BL_PARTIAL`.
    pub write_partial: bool,
    /// `WRITE_BLK_MISALIGN`.
    pub write_misalign: bool,
    /// `DSR_IMP`.
    pub dsr_imp: bool,
    /// `PERM_WRITE_PROTECT | TMP_WRITE_PROTECT` (`mmc_card_set_readonly`).
    pub readonly: bool,
    /// The card is block addressed (`mmc_card_set_blockaddr`: SD CSD v2/v3).
    pub blockaddr: bool,
    /// `C_SIZE >= 0xFFFF`: SDXC (`mmc_card_set_ext_capacity`).
    pub ext_capacity: bool,
    /// `C_SIZE >= 0x400000` on a card that answered ACMD41 with HO2T: SDUC
    /// (`mmc_card_set_ult_capacity`).
    pub ult_capacity: bool,
}

impl Csd {
    /// `mmc_decode_csd` (sd.c). `is_sduc` is `(rocr & (SD_OCR_CCS |
    /// SD_OCR_2T)) == both`. `None` for an unknown structure version.
    #[must_use]
    pub const fn decode_sd(resp: &[u32; 4], is_sduc: bool) -> Option<Self> {
        let csd_struct = unstuff_bits(resp, 126, 2) as u8;
        let m = unstuff_bits(resp, 99, 4) as usize;
        let e = unstuff_bits(resp, 96, 3) as usize;
        let max_dtr = TRAN_EXP[e] * TRAN_MANT[m];
        let cmdclass = unstuff_bits(resp, 84, 12) as u16;
        let readonly = unstuff_bits(resp, 13, 1) != 0;
        match csd_struct {
            0 => {
                let m = unstuff_bits(resp, 115, 4) as usize;
                let e = unstuff_bits(resp, 112, 3) as usize;
                let taac_ns = (TAAC_EXP[e] * TAAC_MANT[m]).div_ceil(10);
                let taac_clks = (unstuff_bits(resp, 104, 8) * 100) as u16;
                let e = unstuff_bits(resp, 47, 3);
                let m = unstuff_bits(resp, 62, 12);
                let capacity = ((1 + m) as u64) << (e + 2);
                let write_blkbits = unstuff_bits(resp, 22, 4);
                let erase_size = if unstuff_bits(resp, 46, 1) != 0 {
                    1
                } else if write_blkbits >= 9 {
                    (unstuff_bits(resp, 39, 7) + 1) << (write_blkbits - 9)
                } else {
                    0
                };
                Some(Self {
                    structure: 0,
                    mmca_vsn: 0,
                    cmdclass,
                    taac_clks,
                    taac_ns,
                    c_size: 0,
                    r2w_factor: unstuff_bits(resp, 26, 3),
                    max_dtr,
                    erase_size,
                    wp_grp_size: 0,
                    read_blkbits: unstuff_bits(resp, 80, 4),
                    write_blkbits,
                    capacity,
                    read_partial: unstuff_bits(resp, 79, 1) != 0,
                    read_misalign: unstuff_bits(resp, 77, 1) != 0,
                    write_partial: unstuff_bits(resp, 21, 1) != 0,
                    write_misalign: unstuff_bits(resp, 78, 1) != 0,
                    dsr_imp: unstuff_bits(resp, 76, 1) != 0,
                    readonly,
                    blockaddr: false,
                    ext_capacity: false,
                    ult_capacity: false,
                })
            }
            1 | 2 => {
                let m = if csd_struct == 1 {
                    unstuff_bits(resp, 48, 22)
                } else {
                    unstuff_bits(resp, 48, 28)
                };
                let ult = m >= 0x40_0000 && is_sduc;
                let ext = !ult && m >= 0xffff;
                Some(Self {
                    structure: csd_struct,
                    mmca_vsn: 0,
                    cmdclass,
                    taac_clks: 0,
                    taac_ns: 0,
                    c_size: m,
                    r2w_factor: 4,
                    max_dtr,
                    erase_size: 1,
                    wp_grp_size: 0,
                    read_blkbits: 9,
                    write_blkbits: 9,
                    capacity: ((1 + m) as u64) << 10,
                    read_partial: false,
                    read_misalign: false,
                    write_partial: false,
                    write_misalign: false,
                    dsr_imp: false,
                    readonly,
                    blockaddr: true,
                    ext_capacity: ext,
                    ult_capacity: ult,
                })
            }
            _ => None,
        }
    }

    /// `mmc_decode_csd` (mmc.c): the MMC layout. `None` for structure
    /// version 0 ("unrecognised CSD structure version").
    #[must_use]
    pub const fn decode_mmc(resp: &[u32; 4]) -> Option<Self> {
        let structure = unstuff_bits(resp, 126, 2) as u8;
        if structure == 0 {
            return None;
        }
        let m = unstuff_bits(resp, 115, 4) as usize;
        let e = unstuff_bits(resp, 112, 3) as usize;
        let taac_ns = (TAAC_EXP[e] * TAAC_MANT[m]).div_ceil(10);
        let taac_clks = (unstuff_bits(resp, 104, 8) * 100) as u16;
        let m = unstuff_bits(resp, 99, 4) as usize;
        let e = unstuff_bits(resp, 96, 3) as usize;
        let max_dtr = TRAN_EXP[e] * TRAN_MANT[m];
        let e = unstuff_bits(resp, 47, 3);
        let m = unstuff_bits(resp, 62, 12);
        let capacity = ((1 + m) as u64) << (e + 2);
        let write_blkbits = unstuff_bits(resp, 22, 4);
        let (erase_size, wp_grp_size) = if write_blkbits >= 9 {
            let a = unstuff_bits(resp, 42, 5);
            let b = unstuff_bits(resp, 37, 5);
            (
                ((a + 1) * (b + 1)) << (write_blkbits - 9),
                unstuff_bits(resp, 32, 5),
            )
        } else {
            (0, 0)
        };
        Some(Self {
            structure,
            mmca_vsn: unstuff_bits(resp, 122, 4) as u8,
            cmdclass: unstuff_bits(resp, 84, 12) as u16,
            taac_clks,
            taac_ns,
            c_size: 0,
            r2w_factor: unstuff_bits(resp, 26, 3),
            max_dtr,
            erase_size,
            wp_grp_size,
            read_blkbits: unstuff_bits(resp, 80, 4),
            write_blkbits,
            capacity,
            read_partial: unstuff_bits(resp, 79, 1) != 0,
            read_misalign: unstuff_bits(resp, 77, 1) != 0,
            write_partial: unstuff_bits(resp, 21, 1) != 0,
            write_misalign: unstuff_bits(resp, 78, 1) != 0,
            dsr_imp: unstuff_bits(resp, 76, 1) != 0,
            readonly: false,
            blockaddr: false,
            ext_capacity: false,
            ult_capacity: false,
        })
    }

    /// Capacity in 512-byte sectors (`capacity << (read_blkbits - 9)` as
    /// `mmc_init_erase` and the block layer use it).
    #[inline]
    #[must_use]
    pub const fn sectors(&self) -> u64 {
        if self.read_blkbits >= 9 {
            self.capacity << (self.read_blkbits - 9)
        } else {
            self.capacity >> (9 - self.read_blkbits)
        }
    }
    /// `mmc_card_can_ext_csd`: MMC `SPEC_VERS > 3`.
    #[inline]
    #[must_use]
    pub const fn can_ext_csd(&self) -> bool {
        self.mmca_vsn > 3
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cid::stuff_bits;

    #[test]
    fn sdhc_csd_v2() {
        // 8 GB SDHC: C_SIZE = 15159 → (15160 << 10) sectors = 7.4 GiB
        let mut r = [0u32; 4];
        stuff_bits(&mut r, 126, 2, 1);
        stuff_bits(&mut r, 99, 4, 6); // mant 2.5
        stuff_bits(&mut r, 96, 3, 2); // × 1 Mbit/s
        stuff_bits(&mut r, 84, 12, 0x5b5);
        stuff_bits(&mut r, 48, 22, 15159);
        let csd = Csd::decode_sd(&r, false).unwrap();
        assert_eq!(csd.max_dtr, 25_000_000);
        assert_eq!(csd.cmdclass, 0x5b5);
        assert_eq!(csd.capacity, 15160 << 10);
        assert_eq!(csd.sectors(), csd.capacity);
        assert!(csd.blockaddr && !csd.ext_capacity && !csd.ult_capacity);
        assert_eq!(csd.read_blkbits, 9);
        assert_eq!(csd.erase_size, 1);
        stuff_bits(&mut r, 48, 22, 0x1_0000);
        assert!(Csd::decode_sd(&r, false).unwrap().ext_capacity);
        stuff_bits(&mut r, 126, 2, 2);
        stuff_bits(&mut r, 48, 28, 0x40_0000);
        assert!(Csd::decode_sd(&r, true).unwrap().ult_capacity);
        assert!(!Csd::decode_sd(&r, false).unwrap().ult_capacity);
        stuff_bits(&mut r, 126, 2, 3);
        assert!(Csd::decode_sd(&r, false).is_none());
    }

    #[test]
    fn sdsc_csd_v1_and_mmc() {
        let mut r = [0u32; 4];
        stuff_bits(&mut r, 126, 2, 0);
        stuff_bits(&mut r, 115, 4, 1); // taac mant 1.0
        stuff_bits(&mut r, 112, 3, 6); // × 1 ms
        stuff_bits(&mut r, 104, 8, 0); // nsac
        stuff_bits(&mut r, 99, 4, 5);
        stuff_bits(&mut r, 96, 3, 2);
        stuff_bits(&mut r, 84, 12, 0x1b5);
        stuff_bits(&mut r, 80, 4, 9); // 512 B
        stuff_bits(&mut r, 62, 12, 3999); // c_size
        stuff_bits(&mut r, 47, 3, 7); // c_size_mult
        stuff_bits(&mut r, 46, 1, 1); // erase blk en
        stuff_bits(&mut r, 26, 3, 2); // r2w factor 4
        stuff_bits(&mut r, 22, 4, 9);
        stuff_bits(&mut r, 13, 1, 1); // tmp write protect
        let csd = Csd::decode_sd(&r, false).unwrap();
        assert_eq!(csd.taac_ns, 1_000_000);
        assert_eq!(csd.capacity, 4000 << 9);
        assert_eq!(csd.sectors(), 4000 << 9);
        assert!(!csd.blockaddr && csd.readonly);
        assert_eq!(csd.erase_size, 1);
        assert_eq!(csd.r2w_factor, 2);
        // erase_size from SECTOR_SIZE when ERASE_BLK_EN is clear
        stuff_bits(&mut r, 46, 1, 0);
        stuff_bits(&mut r, 39, 7, 31);
        assert_eq!(Csd::decode_sd(&r, false).unwrap().erase_size, 32);
        // MMC: structure 2, spec version 4
        stuff_bits(&mut r, 126, 2, 2);
        stuff_bits(&mut r, 122, 4, 4);
        stuff_bits(&mut r, 42, 5, 31);
        stuff_bits(&mut r, 37, 5, 31);
        stuff_bits(&mut r, 32, 5, 7);
        let m = Csd::decode_mmc(&r).unwrap();
        assert_eq!(m.mmca_vsn, 4);
        assert!(m.can_ext_csd());
        assert_eq!(m.erase_size, 1024);
        assert_eq!(m.wp_grp_size, 7);
        stuff_bits(&mut r, 126, 2, 0);
        assert!(Csd::decode_mmc(&r).is_none());
    }
}
