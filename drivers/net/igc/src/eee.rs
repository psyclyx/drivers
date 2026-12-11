//! Link power management: Energy Efficient Ethernet (802.3az) and the
//! PCIe Latency Tolerance Reporting thresholds that depend on it (Linux
//! `igc_i225.c` `igc_set_eee_i225()`, `igc_set_ltr_i225()`; `igc_ethtool.c`
//! `igc_ethtool_get_eee()`, `igc_ethtool_set_eee()`; `igc_main.c`
//! `igc_probe()` "Disable EEE for internal PHY devices", the watchdog's
//! "EEE Disabled: unsupported at half duplex").
//!
//! The arithmetic is pure ([`eee_regs`], [`ltr_values`]) and proved in
//! `proofs.rs`; the register sequences around it are thin.

use hw::{Diag, Mmio, Sleep, log};

use crate::ctx::Hw;
use crate::mac::Speed;
use crate::regs::{EEE_SU, EEER, Eeer, IPCNFG, Ipcnfg, LTRC, LTRMAXV, LTRMINV, RXPBS, val};

/// `IGC_EEE_SU_LPI_CLK_STP`: "This bit should not be set in normal
/// operation."
pub const EEE_SU_LPI_CLK_STP: u32 = 0x0080_0000;
/// `IGC_TW_SYSTEM_1000_MASK`.
pub const TW_SYSTEM_1000_MASK: u32 = 0xFF;
/// `IGC_TW_SYSTEM_100_MASK` (shift 8).
pub const TW_SYSTEM_100_MASK: u32 = 0xFF00;
/// `IGC_LTRMINV_SCALE_1024` / `IGC_LTRMAXV_SCALE_1024`.
pub const LTR_SCALE_1024: u32 = 2;
/// `IGC_LTRMINV_SCALE_32768` / `IGC_LTRMAXV_SCALE_32768`.
pub const LTR_SCALE_32768: u32 = 3;

/// Which speeds advertise EEE (`igc_set_eee_i225()`'s `adv2p5G`, `adv1G`,
/// `adv100M`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EeeAdvertise {
    /// 2.5GBASE-T.
    pub adv_2500: bool,
    /// 1000BASE-T.
    pub adv_1000: bool,
    /// 100BASE-TX.
    pub adv_100: bool,
}

impl EeeAdvertise {
    /// Every speed (`igc_reset()`: `igc_set_eee_i225(hw, true, true, true)`).
    pub const ALL: Self = Self {
        adv_2500: true,
        adv_1000: true,
        adv_100: true,
    };
    /// None (`igc_probe()`: `igc_set_eee_i225(hw, false, false, false)`).
    pub const NONE: Self = Self {
        adv_2500: false,
        adv_1000: false,
        adv_100: false,
    };
}

/// `igc_set_eee_i225()`'s register values: with EEE enabled, the
/// requested advertisement bits in `IPCNFG` and `TX_LPI_EN | RX_LPI_EN |
/// LPI_FC` in `EEER`; disabled, all of those cleared. Other bits stay.
#[inline]
#[must_use]
pub const fn eee_regs(
    enable: bool,
    adv: EeeAdvertise,
    ipcnfg: Ipcnfg,
    eeer: Eeer,
) -> (Ipcnfg, Eeer) {
    let lpi = Eeer(0)
        .with(Eeer::TX_LPI_EN, 1)
        .with(Eeer::RX_LPI_EN, 1)
        .with(Eeer::LPI_FC, 1)
        .0;
    if enable {
        let i = ipcnfg
            .with(Ipcnfg::EEE_100M_AN, adv.adv_100 as u32)
            .with(Ipcnfg::EEE_1G_AN, adv.adv_1000 as u32)
            .with(Ipcnfg::EEE_2_5G_AN, adv.adv_2500 as u32);
        (i, Eeer(eeer.0 | lpi))
    } else {
        let i = ipcnfg
            .without(Ipcnfg::EEE_100M_AN)
            .without(Ipcnfg::EEE_1G_AN)
            .without(Ipcnfg::EEE_2_5G_AN);
        (i, Eeer(eeer.0 & !lpi))
    }
}

/// `igc_set_eee_i225()`: program `IPCNFG`/`EEER`, warn if the LPI clock
/// stop bit is set, and read both back (Linux's posted-write flush).
pub fn set_eee<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    enable: bool,
    adv: EeeAdvertise,
) {
    let ipcnfg = hw.read(IPCNFG);
    let eeer = hw.read(EEER);
    if enable && hw.read(EEE_SU) & EEE_SU_LPI_CLK_STP != 0 {
        log!(hw.hal, Debug, "LPI Clock Stop Bit should not be set!");
    }
    let (i, e) = eee_regs(enable, adv, ipcnfg, eeer);
    hw.write(IPCNFG, i);
    hw.write(EEER, e);
    let _ = hw.read(IPCNFG);
    let _ = hw.read(EEER);
}

/// What `igc_ethtool_get_eee()` reports about a negotiated link.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EeeStatus {
    /// EEE is enabled in software (`dev_spec._base.eee_enable`).
    pub enabled: bool,
    /// The link negotiated EEE (`EEER.EEE_NEG`).
    pub active: bool,
    /// Tx LPI is on (`EEER.TX_LPI_EN`).
    pub tx_lpi_enabled: bool,
    /// The partner advertises EEE at 100 / 1000 / 2500.
    pub lp_100: bool,
    /// 1000BASE-T.
    pub lp_1000: bool,
    /// 2.5GBASE-T.
    pub lp_2500: bool,
}

/// `igc_ethtool_get_eee()`'s decode of `EEER` and the partner's 7.61 and
/// 7.63, with "Report correct negotiated EEE status for devices that
/// wrongly report EEE at half-duplex".
#[inline]
#[must_use]
pub const fn eee_status(
    enabled: bool,
    eeer: Eeer,
    lp1: u16,
    lp2: u16,
    half_duplex: bool,
) -> EeeStatus {
    let mut s = EeeStatus {
        enabled,
        active: eeer.is_set(Eeer::EEE_NEG),
        tx_lpi_enabled: eeer.is_set(Eeer::TX_LPI_EN),
        lp_100: lp1 & eth::mmd::MDIO_EEE_100TX != 0,
        lp_1000: lp1 & eth::mmd::MDIO_EEE_1000T != 0,
        lp_2500: lp2 & eth::mmd::MDIO_EEE_2_5GT != 0,
    };
    if half_duplex {
        s.enabled = false;
        s.active = false;
        s.tx_lpi_enabled = false;
    }
    s
}

/// The two LTR register values `igc_set_ltr_i225()` computes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LtrValues {
    /// `LTRMINV` value field (`ltr_min`).
    pub min: u32,
    /// `LTRMINV` scale (`IGC_LTRMINV_SCALE_*`).
    pub min_scale: u32,
    /// `LTRMAXV` value field.
    pub max: u32,
    /// `LTRMAXV` scale.
    pub max_scale: u32,
}

impl LtrValues {
    /// The `LTRMINV` register: `LSNP_REQ | value | scale << 10`.
    #[must_use]
    pub const fn minv(&self) -> u32 {
        val::LTR_LSNP_REQ | self.min | (self.min_scale << val::LTR_SCALE_SHIFT)
    }
    /// The `LTRMAXV` register.
    #[must_use]
    pub const fn maxv(&self) -> u32 {
        val::LTR_LSNP_REQ | self.max | (self.max_scale << val::LTR_SCALE_SHIFT)
    }
}

const fn scale(ns: u32) -> (u32, u32) {
    if ns / 1024 < 1024 {
        (LTR_SCALE_1024, 1024)
    } else {
        (LTR_SCALE_32768, 32768)
    }
}

/// `igc_set_ltr_i225()`'s arithmetic for a link at `mbps` with an Rx
/// packet buffer of `rxpbs_kb` KiB and an EEE wake time of `tw_system_ns`:
/// "Convert size to bytes, subtract the MTU, and then convert the size to
/// bits" (Linux subtracts nothing), `ltr_min = 1000 * size / speed` ns,
/// `ltr_max = ltr_min + tw_system`, each in the smallest scale (1024 or
/// 32768 ns) whose quotient fits ten bits, minus one. Linux's `- 1` would
/// wrap for a zero quotient (an empty buffer, which Linux never
/// programs); this saturates.
#[inline]
#[must_use]
pub const fn ltr_values(mbps: u32, rxpbs_kb: u32, tw_system_ns: u32) -> LtrValues {
    let size = (rxpbs_kb & val::RXPBS_SIZE_MASK) * 1024 * 8;
    let speed = if mbps == 0 { 1 } else { mbps };
    let ltr_min = (1000 * size) / speed;
    let ltr_max = ltr_min.saturating_add(tw_system_ns);
    let (min_scale, min_div) = scale(ltr_min);
    let (max_scale, max_div) = scale(ltr_max);
    LtrValues {
        min: (ltr_min / min_div).saturating_sub(1),
        min_scale,
        max: (ltr_max / max_div).saturating_sub(1),
        max_scale,
    }
}

/// `igc_set_ltr_i225()`'s `tw_system` from `EEE_SU`: the wake time field
/// for the link speed, in 500 ns units; 0 when EEE is off or at 10 Mb/s.
#[inline]
#[must_use]
pub const fn tw_system_ns(eee_enabled: bool, speed: Speed, eee_su: u32) -> u32 {
    if !eee_enabled || matches!(speed, Speed::M10) {
        return 0;
    }
    if matches!(speed, Speed::M100) {
        ((eee_su & TW_SYSTEM_100_MASK) >> 8) * 500
    } else {
        (eee_su & TW_SYSTEM_1000_MASK) * 500
    }
}

/// `igc_set_ltr_i225()`: with a link, enable "EEE LTR max send" when EEE
/// is on (and not at 10 Mb/s), compute the thresholds from `RXPBS` and
/// write each LTR register only if its value field changed. Without a
/// link nothing is written ("LTR thresholds are zero").
pub fn set_ltr<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    link: Option<Speed>,
    eee_enabled: bool,
) -> Option<LtrValues> {
    let speed = link?;
    let mut tw = 0;
    if eee_enabled && speed != Speed::M10 {
        hw.modify(LTRC, |c| c | val::LTRC_EEEMS_EN);
        tw = tw_system_ns(true, speed, hw.read(EEE_SU));
    }
    let v = ltr_values(speed.mbps(), hw.read(RXPBS), tw);
    if hw.read(LTRMINV) & val::LTR_VALUE_MASK != v.min {
        hw.write(LTRMINV, v.minv());
    }
    if hw.read(LTRMAXV) & val::LTR_VALUE_MASK != v.max {
        hw.write(LTRMAXV, v.maxv());
    }
    Some(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eee_bits_follow_igc_set_eee_i225() {
        let (i, e) = eee_regs(true, EeeAdvertise::ALL, Ipcnfg(0x1), Eeer(0x8000_0000));
        assert_eq!(i.0, 0x1 | 0x1C);
        assert_eq!(e.0, 0x8000_0000 | 0x0007_0000);
        let (i, e) = eee_regs(false, EeeAdvertise::ALL, i, e);
        assert_eq!((i.0, e.0), (0x1, 0x8000_0000));
        let (i, _) = eee_regs(
            true,
            EeeAdvertise {
                adv_2500: false,
                ..EeeAdvertise::ALL
            },
            Ipcnfg(0x1C),
            Eeer(0),
        );
        assert_eq!(i.0, 0x0C);
        let s = eee_status(true, Eeer(0x2001_0000), 0x6, 0x1, false);
        assert!(s.active && s.tx_lpi_enabled && s.lp_100 && s.lp_1000 && s.lp_2500);
        assert!(!eee_status(true, Eeer(0x2001_0000), 0, 0, true).active);
    }

    #[test]
    fn ltr_follows_igc_set_ltr_i225() {
        // RXPBS 34 KiB at 2.5 Gb/s: size 278528 bits, 111411 ns, /1024.
        let v = ltr_values(2500, 0xA2, 0);
        assert_eq!((v.min, v.min_scale), (111_411 / 1024 - 1, LTR_SCALE_1024));
        // At 1 Gb/s with a 17 us wake time.
        let v = ltr_values(1000, 34, 17_000);
        assert_eq!(v.min, 278_528 / 1024 - 1);
        assert_eq!(v.max, (278_528 + 17_000) / 1024 - 1);
        assert_eq!(v.minv(), 0x8000 | v.min | (2 << 10));
        // 10 Mb/s needs the 32768 ns scale.
        let v = ltr_values(10, 34, 0);
        assert_eq!(
            (v.min, v.min_scale),
            (27_852_800 / 32768 - 1, LTR_SCALE_32768)
        );
        // Small buffer fast link: the 1024 ns scale.
        let v = ltr_values(2500, 4, 0);
        assert_eq!((v.min, v.min_scale), (13107 / 1024 - 1, LTR_SCALE_1024));
        assert_eq!(tw_system_ns(true, Speed::M100, 0x1234), 0x12 * 500);
        assert_eq!(tw_system_ns(true, Speed::M2500, 0x1234), 0x34 * 500);
        assert_eq!(tw_system_ns(true, Speed::M10, 0x1234), 0);
        assert_eq!(tw_system_ns(false, Speed::M1000, 0x1234), 0);
        assert_eq!(ltr_values(10, 0, 0).min, 0, "saturates where Linux wraps");
    }
}
