//! The Operation Conditions Register and the voltage arithmetic around it
//! (`include/linux/mmc/host.h` `MMC_VDD_*`, `sd.h` `SD_OCR_*`,
//! `mmc_select_voltage`, `sdhci_get_vdd_value`, `sd_get_host_max_current`).

use crate::regs::{MaxCurrent, PowerControl};

/// `MMC_VDD_*` bits of the OCR.
pub mod vdd {
    /// `MMC_VDD_165_195`.
    pub const V165_195: u32 = 0x0000_0080;
    /// `MMC_VDD_20_21`.
    pub const V20_21: u32 = 0x0000_0100;
    /// `MMC_VDD_27_28`.
    pub const V27_28: u32 = 0x0000_8000;
    /// `MMC_VDD_28_29`.
    pub const V28_29: u32 = 0x0001_0000;
    /// `MMC_VDD_29_30`.
    pub const V29_30: u32 = 0x0002_0000;
    /// `MMC_VDD_30_31`.
    pub const V30_31: u32 = 0x0004_0000;
    /// `MMC_VDD_31_32`.
    pub const V31_32: u32 = 0x0008_0000;
    /// `MMC_VDD_32_33`.
    pub const V32_33: u32 = 0x0010_0000;
    /// `MMC_VDD_33_34`.
    pub const V33_34: u32 = 0x0020_0000;
    /// `MMC_VDD_34_35`.
    pub const V34_35: u32 = 0x0040_0000;
    /// `MMC_VDD_35_36`.
    pub const V35_36: u32 = 0x0080_0000;
}

/// `SD_OCR_S18R` / `SD_ROCR_S18A`: 1.8 V switching request / accepted.
pub const SD_OCR_S18R: u32 = 1 << 24;
/// `SD_OCR_2T`: HO2T/CO2T, SDUC support.
pub const SD_OCR_2T: u32 = 1 << 27;
/// `SD_OCR_XPC`: SDXC power control (host can supply > 150 mA).
pub const SD_OCR_XPC: u32 = 1 << 28;
/// `SD_OCR_CCS`: Card Capacity Status (block addressing).
pub const SD_OCR_CCS: u32 = 1 << 30;
/// `MMC_CARD_BUSY`: power-up complete when set.
pub const CARD_BUSY: u32 = 1 << 31;
/// eMMC OCR bit 30 as the host sets it: "we support high capacity"
/// (`mmc_send_op_cond(host, ocr | (1 << 30), ..)`); in the response,
/// sector addressing (`rocr & BIT(30)`).
pub const MMC_OCR_HCS: u32 = 1 << 30;

/// An OCR word.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Ocr(pub u32);

impl Ocr {
    /// `mmc_attach_sd`: "Some SD cards claims an out of spec VDD voltage
    /// range. Let's treat these bits as being in-valid and especially also
    /// bit7."
    #[inline]
    #[must_use]
    pub const fn sd_sanitised(self) -> Self {
        Self(self.0 & !0x7fff)
    }
    /// Card power-up complete (`MMC_CARD_BUSY` set).
    #[inline]
    #[must_use]
    pub const fn ready(self) -> bool {
        self.0 & CARD_BUSY != 0
    }
    /// `SD_OCR_CCS` in a response.
    #[inline]
    #[must_use]
    pub const fn ccs(self) -> bool {
        self.0 & SD_OCR_CCS != 0
    }
    /// `SD_ROCR_S18A` in a response.
    #[inline]
    #[must_use]
    pub const fn s18a(self) -> bool {
        self.0 & SD_OCR_S18R != 0
    }
    /// `mmc_sd_init_card`: `(rocr & (CCS | 2T)) == (CCS | 2T)`, an SDUC card.
    #[inline]
    #[must_use]
    pub const fn is_sduc(self) -> bool {
        self.0 & (SD_OCR_CCS | SD_OCR_2T) == (SD_OCR_CCS | SD_OCR_2T)
    }
    /// The voltage window bits (23:0 of the card's OCR, 7..23 meaningful).
    #[inline]
    #[must_use]
    pub const fn voltages(self) -> u32 {
        self.0 & 0x00ff_ffff
    }
}

/// `mmc_select_voltage` without the full-power-cycle branch: intersect the
/// card's window with the host's, warn-and-drop bits below bit 7, and keep
/// the top two adjacent ranges (`3 << (bit - 1)` where `bit` is the highest
/// set). `None` when there is no common voltage ("no support for card's
/// volts"). Returns the OCR to negotiate with and the `ios.vdd` bit index.
#[must_use]
pub const fn select_voltage(host_ocr_avail: u32, card_ocr: u32) -> Option<(u32, u8)> {
    let ocr = (card_ocr & !0x7f) & host_ocr_avail;
    if ocr == 0 {
        return None;
    }
    let bit = ocr.ilog2(); // fls(ocr) - 1
    let ocr = ocr & (3 << (bit - 1));
    Some((ocr, bit as u8))
}

/// `host->ios.vdd = fls(ocr) - 1` in `mmc_power_up`.
#[inline]
#[must_use]
pub const fn vdd_bit(ocr: u32) -> u8 {
    if ocr == 0 { 0 } else { ocr.ilog2() as u8 }
}

/// `sdhci_get_vdd_value(vdd)`: the `POWER_CONTROL` voltage byte for an
/// `ios.vdd` bit index, or `None` ("Invalid vdd").
#[inline]
#[must_use]
pub const fn power_control_voltage(vdd_bit: u8) -> Option<u8> {
    if vdd_bit >= 32 {
        return None;
    }
    match 1u32 << vdd_bit {
        vdd::V165_195 | vdd::V20_21 => Some(PowerControl::V180),
        vdd::V29_30 | vdd::V30_31 => Some(PowerControl::V300),
        vdd::V32_33 | vdd::V33_34 | vdd::V34_35 | vdd::V35_36 => Some(PowerControl::V330),
        _ => None,
    }
}

/// `sd_get_host_max_current`: the host's current limit in mA at the
/// voltage of `vdd_bit`, from the `MAX_CURRENT` capabilities.
#[inline]
#[must_use]
pub const fn host_max_current(vdd_bit: u8, max_current: MaxCurrent) -> u32 {
    if vdd_bit >= 32 {
        return 0;
    }
    match 1u32 << vdd_bit {
        vdd::V165_195 => max_current.ma_180(),
        vdd::V29_30 | vdd::V30_31 => max_current.ma_300(),
        vdd::V32_33 | vdd::V33_34 => max_current.ma_330(),
        _ => 0,
    }
}

/// `sdhci_setup_host`: the host's available OCR from its capabilities
/// (`SDHCI_CAN_VDD_330` → 3.2-3.4 V, `_300` → 2.9-3.1 V, `_180` →
/// 1.65-1.95 V).
#[inline]
#[must_use]
pub const fn ocr_avail(can_330: bool, can_300: bool, can_180: bool) -> u32 {
    let mut o = 0;
    if can_330 {
        o |= vdd::V32_33 | vdd::V33_34;
    }
    if can_300 {
        o |= vdd::V29_30 | vdd::V30_31;
    }
    if can_180 {
        o |= vdd::V165_195;
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn voltage_selection() {
        let host = ocr_avail(true, false, true);
        assert_eq!(host, 0x0030_0080);
        // A card offering 2.7-3.6 V: pick 3.2-3.4 V, vdd bit 21.
        let (ocr, bit) = select_voltage(host, 0x00ff_8000).unwrap();
        assert_eq!(ocr, vdd::V32_33 | vdd::V33_34);
        assert_eq!(bit, 21);
        assert_eq!(power_control_voltage(bit), Some(PowerControl::V330));
        // 1.8 V only host and card
        let (ocr, bit) = select_voltage(vdd::V165_195, 0x00ff_80ff).unwrap();
        assert_eq!(ocr, vdd::V165_195);
        assert_eq!(bit, 7);
        assert_eq!(power_control_voltage(7), Some(PowerControl::V180));
        assert_eq!(power_control_voltage(17), Some(PowerControl::V300));
        assert_eq!(power_control_voltage(10), None);
        assert!(select_voltage(host, 0x0000_007f).is_none());
        assert!(select_voltage(vdd::V29_30, vdd::V32_33).is_none());
        assert_eq!(vdd_bit(0), 0);
        assert_eq!(vdd_bit(0x0030_0000), 21);
        let mc = MaxCurrent(0x0032_0032);
        assert_eq!(host_max_current(21, mc), 200);
        assert_eq!(host_max_current(7, mc), 200);
        assert_eq!(host_max_current(17, mc), 0);
        assert_eq!(host_max_current(12, mc), 0);
        let o = Ocr(0xc0ff_80ff);
        assert!(o.ready() && o.ccs() && !o.s18a() && !o.is_sduc());
        assert_eq!(o.sd_sanitised().0, 0xc0ff_8000);
        assert!(Ocr(SD_OCR_CCS | SD_OCR_2T).is_sduc());
    }
}
