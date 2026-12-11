//! SD Configuration Register (SCR), SD Status (SSR) and the CMD6 switch
//! function status (Linux `mmc_decode_scr`, `mmc_read_ssr`,
//! `mmc_read_switch` / `mmc_sd_switch`; SD Physical Layer §5.6, §4.10.2,
//! §4.3.10).
//!
//! All three arrive on the data lines big-endian. [`Scr::decode`] takes the
//! 8 bytes ACMD51 returns, [`SdStatus::decode`] the 64 bytes of ACMD13 and
//! [`SwitchStatus`] wraps the 64 bytes of CMD6.

use pure_hw::ByteSource;

use super::cid::unstuff_bits;

/// `SCR_SPEC_VER_*`.
pub mod spec {
    /// `SCR_SPEC_VER_0`: 1.0-1.01.
    pub const V0: u8 = 0;
    /// `SCR_SPEC_VER_1`: 1.10.
    pub const V1: u8 = 1;
    /// `SCR_SPEC_VER_2`: 2.00-3.0X.
    pub const V2: u8 = 2;
}

/// `SD_SCR_BUS_WIDTH_1`.
pub const SCR_BUS_WIDTH_1: u8 = 1 << 0;
/// `SD_SCR_BUS_WIDTH_4`.
pub const SCR_BUS_WIDTH_4: u8 = 1 << 2;
/// `SD_SCR_CMD20_SUPPORT`.
pub const SCR_CMD20: u8 = 1 << 0;
/// `SD_SCR_CMD23_SUPPORT`.
pub const SCR_CMD23: u8 = 1 << 1;
/// `SD_SCR_CMD48_SUPPORT`.
pub const SCR_CMD48: u8 = 1 << 2;
/// `SD_SCR_CMD58_SUPPORT`.
pub const SCR_CMD58: u8 = 1 << 3;

/// A decoded SCR (`struct sd_scr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Scr {
    /// `SD_SPEC` (`sda_vsn`).
    pub sda_vsn: u8,
    /// `SD_SPEC3`.
    pub sda_spec3: bool,
    /// `SD_SPEC4`.
    pub sda_spec4: bool,
    /// `SD_SPECX`.
    pub sda_specx: u8,
    /// `SD_BUS_WIDTHS` (`bus_widths`).
    pub bus_widths: u8,
    /// `CMD_SUPPORT` (`cmds`).
    pub cmds: u8,
    /// `DATA_STAT_AFTER_ERASE`: erased bytes read as 0xFF (`erased_byte`).
    pub erased_byte: u8,
}

impl Scr {
    /// `mmc_decode_scr` over the 8 bytes ACMD51 returns. `None` when the
    /// structure version is not 0 or the mandatory bus widths (1 and 4)
    /// are missing ("invalid bus width").
    #[must_use]
    pub fn decode(bytes: &[u8; 8]) -> Option<Self> {
        let raw0 = u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let raw1 = u32::from_be_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        // resp[3] = raw_scr[1]; resp[2] = raw_scr[0];
        let resp = [0, 0, raw0, raw1];
        if unstuff_bits(&resp, 60, 4) != 0 {
            return None;
        }
        let sda_vsn = unstuff_bits(&resp, 56, 4) as u8;
        let bus_widths = unstuff_bits(&resp, 48, 4) as u8;
        let sda_spec3 = sda_vsn == spec::V2 && unstuff_bits(&resp, 47, 1) != 0;
        let (sda_spec4, sda_specx) = if sda_spec3 {
            (
                unstuff_bits(&resp, 42, 1) != 0,
                unstuff_bits(&resp, 38, 4) as u8,
            )
        } else {
            (false, 0)
        };
        let erased_byte = if unstuff_bits(&resp, 55, 1) != 0 {
            0xff
        } else {
            0
        };
        let cmds = if sda_spec4 {
            unstuff_bits(&resp, 32, 4) as u8
        } else if sda_spec3 {
            unstuff_bits(&resp, 32, 2) as u8
        } else {
            0
        };
        if bus_widths & SCR_BUS_WIDTH_1 == 0 || bus_widths & SCR_BUS_WIDTH_4 == 0 {
            return None;
        }
        Some(Self {
            sda_vsn,
            sda_spec3,
            sda_spec4,
            sda_specx,
            bus_widths,
            cmds,
            erased_byte,
        })
    }
    /// Does the card support 4-bit data (`SD_SCR_BUS_WIDTH_4`)?
    #[inline]
    #[must_use]
    pub const fn wide_bus(&self) -> bool {
        self.bus_widths & SCR_BUS_WIDTH_4 != 0
    }
}

/// `sd_au_size[]`: allocation unit sizes in sectors by `AU_SIZE`.
pub const SD_AU_SIZE: [u32; 16] = [
    0,
    16 * 1024 / 512,
    32 * 1024 / 512,
    64 * 1024 / 512,
    128 * 1024 / 512,
    256 * 1024 / 512,
    512 * 1024 / 512,
    1024 * 1024 / 512,
    2 * 1024 * 1024 / 512,
    4 * 1024 * 1024 / 512,
    8 * 1024 * 1024 / 512,
    12 * 1024 * 1024 / 512,
    16 * 1024 * 1024 / 512,
    24 * 1024 * 1024 / 512,
    32 * 1024 * 1024 / 512,
    64 * 1024 * 1024 / 512,
];

/// The decoded SD Status (`struct sd_ssr` plus the discard flag).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct SdStatus {
    /// Allocation unit in sectors (`au`), 0 if unspecified or invalid.
    pub au: u32,
    /// Erase timeout per AU in ms (`erase_timeout`), 0 if unspecified.
    pub erase_timeout: u32,
    /// Erase offset in ms (`erase_offset`).
    pub erase_offset: u32,
    /// `DISCARD_SUPPORT` (bit 313, SD 5.1).
    pub discard_support: bool,
    /// `SPEED_CLASS` (bits 447:440).
    pub speed_class: u8,
    /// `UHS_SPEED_GRADE` (bits 399:396).
    pub uhs_speed_grade: u8,
}

impl SdStatus {
    /// `mmc_read_ssr`'s decoding over the 64 bytes ACMD13 returns.
    /// `sda_spec3` relaxes the AU size check ("au <= 9 || sda_spec3").
    #[must_use]
    pub fn decode(bytes: &[u8; 64], sda_spec3: bool) -> Self {
        let mut raw = [0u32; 16];
        for (i, w) in raw.iter_mut().enumerate() {
            *w = u32::from_be_bytes([
                bytes[4 * i],
                bytes[4 * i + 1],
                bytes[4 * i + 2],
                bytes[4 * i + 3],
            ]);
        }
        // unstuff_bits only sees four words: offset the bit positions.
        let top: [u32; 4] = [raw[0], raw[1], raw[2], raw[3]];
        let au_code = unstuff_bits(&top, 428 - 384, 4);
        let mut s = Self {
            speed_class: unstuff_bits(&top, 440 - 384, 8) as u8,
            uhs_speed_grade: unstuff_bits(&top, 396 - 384, 4) as u8,
            ..Self::default()
        };
        if au_code != 0 && (au_code <= 9 || sda_spec3) {
            s.au = SD_AU_SIZE[au_code as usize];
            let es = unstuff_bits(&top, 408 - 384, 16);
            let et = unstuff_bits(&top, 402 - 384, 6);
            if es != 0 && et != 0 {
                let eo = unstuff_bits(&top, 400 - 384, 2);
                s.erase_timeout = (et * 1000) / es;
                s.erase_offset = eo * 1000;
            }
        }
        let w6 = [0, 0, 0, raw[6]];
        s.discard_support = unstuff_bits(&w6, 313 - 288, 1) != 0;
        s
    }
}

/// `SD_SWITCH_*` function groups and values.
pub mod switch {
    /// `SD_SWITCH_CHECK`: mode 0, query.
    pub const CHECK: bool = false;
    /// `SD_SWITCH_SET`: mode 1, switch.
    pub const SET: bool = true;
    /// `SD_SWITCH_GRP_ACCESS`: function group 1 (bus speed), 0-based.
    pub const GRP_ACCESS: u8 = 0;
    /// Function group 3 (driver strength), 0-based (`sd_select_driver_type`).
    pub const GRP_DRIVER: u8 = 2;
    /// Function group 4 (current limit), 0-based (`sd_set_current_limit`).
    pub const GRP_CURRENT: u8 = 3;
    /// `SD_SWITCH_ACCESS_DEF`.
    pub const ACCESS_DEF: u8 = 0;
    /// `SD_SWITCH_ACCESS_HS` / `HIGH_SPEED_BUS_SPEED` / `UHS_SDR25_BUS_SPEED`.
    pub const ACCESS_HS: u8 = 1;
    /// `UHS_SDR12_BUS_SPEED`.
    pub const SDR12: u8 = 0;
    /// `UHS_SDR25_BUS_SPEED`.
    pub const SDR25: u8 = 1;
    /// `UHS_SDR50_BUS_SPEED`.
    pub const SDR50: u8 = 2;
    /// `UHS_SDR104_BUS_SPEED`.
    pub const SDR104: u8 = 3;
    /// `UHS_DDR50_BUS_SPEED`.
    pub const DDR50: u8 = 4;
    /// `SD_SET_CURRENT_LIMIT_200`.
    pub const CURRENT_200: u8 = 0;
    /// `SD_SET_CURRENT_LIMIT_400`.
    pub const CURRENT_400: u8 = 1;
    /// `SD_SET_CURRENT_LIMIT_600`.
    pub const CURRENT_600: u8 = 2;
    /// `SD_SET_CURRENT_LIMIT_800`.
    pub const CURRENT_800: u8 = 3;
    /// `SD_DRIVER_TYPE_B` as a support bit.
    pub const DRIVER_TYPE_B: u8 = 0x01;
    /// `SD_DRIVER_TYPE_A`.
    pub const DRIVER_TYPE_A: u8 = 0x02;
    /// `SD_DRIVER_TYPE_C`.
    pub const DRIVER_TYPE_C: u8 = 0x04;
    /// `SD_DRIVER_TYPE_D`.
    pub const DRIVER_TYPE_D: u8 = 0x08;

    /// `mmc_sd_switch`'s argument: mode in bit 31, every group at 0xF
    /// (no change) except `group`, which gets `value`.
    #[inline]
    #[must_use]
    pub const fn arg(set: bool, group: u8, value: u8) -> u32 {
        let value = (value & 0xf) as u32;
        let mut a = ((set as u32) << 31) | 0x00ff_ffff;
        a &= !(0xf << (group * 4));
        a |= value << (group * 4);
        a
    }
}

/// The 512-bit (64-byte) CMD6 status, big-endian, as Linux indexes it
/// (`status[i]` is byte `i`, so `status[13]` holds bits 407:400, the low
/// byte of the group 1 function support field).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SwitchStatus<'a>(pub &'a [u8; 64]);

impl SwitchStatus<'_> {
    /// Maximum current/power consumption (bits 511:496), in mA.
    #[inline]
    #[must_use]
    pub fn max_current(&self) -> u16 {
        u16::from_be_bytes([self.0[0], self.0[1]])
    }
    /// Function support bits of 0-based `group` (bits 415:400 are group 1,
    /// 431:416 group 2, ...).
    #[inline]
    #[must_use]
    pub fn supported(&self, group: u8) -> u16 {
        let i = 12 - 2 * usize::from(group);
        u16::from_be_bytes([self.0[i], self.0[i + 1]])
    }
    /// The function selected in 0-based `group` after a switch (bits
    /// 379:376 are group 1, 383:380 group 2, ...): `status[16] & 0xF` for
    /// group 1, `status[15] & 0xF` for group 3, `status[15] >> 4` for
    /// group 4.
    #[inline]
    #[must_use]
    pub fn selected(&self, group: u8) -> u8 {
        let byte = self.0[16 - usize::from(group) / 2];
        if group.is_multiple_of(2) {
            byte & 0xf
        } else {
            byte >> 4
        }
    }
    /// `status[13]`: the bus speed mode support byte (`sd3_bus_mode`).
    #[inline]
    #[must_use]
    pub fn bus_speed_support(&self) -> u8 {
        self.0[13]
    }
    /// `status[9]`: driver strength support (`sd3_drv_type`).
    #[inline]
    #[must_use]
    pub fn driver_type_support(&self) -> u8 {
        self.0[9]
    }
    /// `status[7] | status[6] << 8`: current limit support (`sd3_curr_limit`).
    #[inline]
    #[must_use]
    pub fn current_limit_support(&self) -> u16 {
        u16::from(self.0[7]) | (u16::from(self.0[6]) << 8)
    }
    /// Data structure version (bits 375:368).
    #[inline]
    #[must_use]
    pub fn version(&self) -> u8 {
        self.0[17]
    }
}

/// Read a big-endian 64-byte switch status out of a byte source (a DMA
/// buffer the card filled).
#[must_use]
pub fn read_switch_status<B: ByteSource + ?Sized>(src: &B) -> [u8; 64] {
    src.array_at::<64>(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scr_of_a_v3_card() {
        // SCR 02 b5 80 03 00 00 00 00: v2, spec3, widths 1+4, cmd23
        let scr = Scr::decode(&[0x02, 0xb5, 0x80, 0x03, 0, 0, 0, 0]).unwrap();
        assert_eq!(scr.sda_vsn, 2);
        assert!(scr.sda_spec3);
        assert!(!scr.sda_spec4);
        assert_eq!(scr.bus_widths, 5);
        assert!(scr.wide_bus());
        assert_eq!(scr.erased_byte, 0xff);
        assert_eq!(scr.cmds, 0x3);
        // structure != 0 rejected; missing 4-bit width rejected
        assert!(Scr::decode(&[0x12, 0xb5, 0x80, 0x03, 0, 0, 0, 0]).is_none());
        assert!(Scr::decode(&[0x02, 0x11, 0x80, 0x03, 0, 0, 0, 0]).is_none());
        // spec4 card: 4 cmd bits
        let s4 = Scr::decode(&[0x02, 0xb5, 0x84, 0x0f, 0, 0, 0, 0]).unwrap();
        assert!(s4.sda_spec4);
        assert_eq!(s4.cmds, 0xf);
        assert_eq!(s4.sda_specx, 0);
    }

    #[test]
    fn switch_status_indexing() {
        let mut b = [0u8; 64];
        b[0] = 0x01;
        b[1] = 0x90; // 400 mA
        b[12] = 0x80;
        b[13] = 0x1f; // group 1: SDR12..DDR50 + bit 15
        b[9] = 0x05; // group 3 support: B, C
        b[6] = 0x00;
        b[7] = 0x0f; // group 4
        b[16] = 0x03; // group 1 selected: SDR104
        b[15] = 0x32; // group 4 selected 3, group 3 selected 2
        let s = SwitchStatus(&b);
        assert_eq!(s.max_current(), 400);
        assert_eq!(s.supported(switch::GRP_ACCESS), 0x801f);
        assert_eq!(s.bus_speed_support(), 0x1f);
        assert_eq!(s.driver_type_support(), 0x05);
        assert_eq!(s.current_limit_support(), 0x0f);
        assert_eq!(s.selected(switch::GRP_ACCESS), 3);
        assert_eq!(s.selected(switch::GRP_DRIVER), 2);
        assert_eq!(s.selected(switch::GRP_CURRENT), 3);
        assert_eq!(switch::arg(switch::SET, 0, 1), 0x80ff_fff1);
        assert_eq!(switch::arg(switch::CHECK, 0, 0), 0x00ff_fff0);
        assert_eq!(switch::arg(switch::SET, 3, 2), 0x80ff_2fff);
        assert_eq!(read_switch_status(&b[..]), b);
    }

    #[test]
    fn sd_status_au() {
        let mut b = [0u8; 64];
        // AU_SIZE at bits 431:428 = byte 10 high nibble; speed class byte 8
        b[8] = 4;
        b[10] = 0x90; // AU = 9 → 4 MiB
        // ERASE_SIZE bits 423:408 = bytes 11,12; ERASE_TIMEOUT 407:402, ERASE_OFFSET 401:400
        b[11] = 0x00;
        b[12] = 0x08; // es = 8
        b[13] = 0x0c | 0x1; // et = 3 (bits 7:2 = 000011) → 0x0c; eo = 1
        b[14] = 0x30; // UHS_SPEED_GRADE bits 399:396 = 3
        b[24] = 0x02; // bit 313: raw[6] = bytes 24..28, bit 313-288 = 25 → byte 24 bit 1
        let s = SdStatus::decode(&b, true);
        assert_eq!(s.au, 8192);
        assert_eq!(s.erase_timeout, 3000 / 8);
        assert_eq!(s.erase_offset, 1000);
        assert_eq!(s.speed_class, 4);
        assert_eq!(s.uhs_speed_grade, 3);
        assert!(s.discard_support);
        // AU code 10 needs spec3
        b[10] = 0xa0;
        assert_eq!(SdStatus::decode(&b, false).au, 0);
        assert_eq!(SdStatus::decode(&b, true).au, SD_AU_SIZE[10]);
    }
}
