//! Flow control as the Intel families configure it (Linux
//! `e1000e_setup_link_generic()`, `igb_setup_link()`, `igc_setup_link()`,
//! `*_set_fc_watermarks()`, `*_set_default_fc()`,
//! `*_phy_setup_autoneg()`'s pause bits). The IEEE resolution itself is
//! `eth::pause::resolve`.

use eth::mii::{ADVERTISE_PAUSE_ASYM, ADVERTISE_PAUSE_CAP};
use eth::pause::FcMode;

use crate::nvm::word;

/// `struct e1000_fc_info`: what the caller asked for, what is in effect,
/// and the receive-threshold watermarks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowControl {
    /// `FCRTH`, bytes (16-byte granularity).
    pub high_water: u32,
    /// `FCRTL`, bytes.
    pub low_water: u32,
    /// `FCTTV`.
    pub pause_time: u16,
    /// Set `FCRTL.XONE`.
    pub send_xon: bool,
    /// Resolve strictly per IEEE (no "Rx pause when the partner
    /// advertises nothing").
    pub strict_ieee: bool,
    /// What the caller asked for; `None` takes the NVM's word
    /// (`e1000_fc_default`, Linux's default).
    pub requested: Option<FcMode>,
    /// What is in effect after autoneg.
    pub current: FcMode,
}

impl FlowControl {
    /// Linux's defaults: mode from the NVM, `pause_time` 0xFFFF, `XON`
    /// frames on.
    pub const LINUX: Self = Self {
        high_water: 0,
        low_water: 0,
        pause_time: 0xFFFF,
        send_xon: true,
        strict_ieee: false,
        requested: None,
        current: FcMode::None,
    };

    /// `*_set_fc_watermarks()`: the `(FCRTL, FCRTH)` values; zero unless
    /// we send pause frames.
    #[inline]
    #[must_use]
    pub const fn watermark_regs(&self) -> (u32, u32) {
        if self.current.tx_pause() {
            let mut l = self.low_water;
            if self.send_xon {
                l |= FCRTL_XONE;
            }
            (l, self.high_water)
        } else {
            (0, 0)
        }
    }
}

/// `E1000_FCRTL_XONE`.
pub const FCRTL_XONE: u32 = 0x8000_0000;

/// What the Intel PHY setup advertises for `mode` (`NWAY_AR_PAUSE`,
/// `NWAY_AR_ASM_DIR`): "Rx Flow control is enabled, and Tx Flow control is
/// disabled, by a software over-ride" advertises both bits, as does full;
/// Tx only advertises `ASM_DIR`. (Unlike `eth::pause::advertise`, Linux's
/// `mii.h` reading, full advertises both.)
#[inline]
#[must_use]
pub const fn advertisement(mode: FcMode) -> u16 {
    match mode {
        FcMode::None => 0,
        FcMode::RxPause | FcMode::Full => ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM,
        FcMode::TxPause => ADVERTISE_PAUSE_ASYM,
    }
}

/// `*_set_default_fc()`: the mode NVM init control word 2 (`0x0F`) asks
/// for.
#[inline]
#[must_use]
pub const fn from_nvm_word0f(w: u16) -> FcMode {
    let pause = w & word::WORD0F_PAUSE_MASK;
    if pause == 0 {
        FcMode::None
    } else if pause == word::WORD0F_ASM_DIR {
        FcMode::TxPause
    } else {
        FcMode::Full
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intel_pause_bits() {
        assert_eq!(advertisement(FcMode::Full), 0x0C00);
        assert_eq!(advertisement(FcMode::RxPause), 0x0C00);
        assert_eq!(advertisement(FcMode::TxPause), 0x0800);
        assert_eq!(from_nvm_word0f(0), FcMode::None);
        assert_eq!(from_nvm_word0f(0x2000), FcMode::TxPause);
        assert_eq!(from_nvm_word0f(0x3000), FcMode::Full);
        let mut fc = FlowControl::LINUX;
        assert_eq!(fc.watermark_regs(), (0, 0));
        fc.current = FcMode::Full;
        fc.low_water = 0x100;
        fc.high_water = 0x200;
        assert_eq!(fc.watermark_regs(), (0x8000_0100, 0x200));
    }
}
