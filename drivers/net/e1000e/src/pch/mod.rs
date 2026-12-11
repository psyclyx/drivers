//! ICH8/ICH9/ICH10 and PCH (82577/82578/82579/I217/I218/I219): the parts
//! of Linux `ich8lan.c` that are this family's own, carved by concern
//! (`docs/cohesion-pass-4.md` D8.4) and keyed by [`crate::chip::Chip`]
//! rows: [`flash`] (NVM), [`phy`] (PHY bring-up and workarounds),
//! [`power`] (EEE, K1, ULP), [`link`] (reset, init, link), [`filters`]
//! (shared receive addresses, LEDs, manageability).

use crate::quirks::dev_id;

pub mod filters;
pub mod flash;
pub mod link;
pub mod phy;
pub mod power;

pub use filters::*;
pub use flash::*;
pub use link::*;
pub use phy::*;
pub use power::*;

/// `enum e1000_ulp_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UlpState {
    /// Not known (after power-up).
    #[default]
    Unknown,
    /// ULP off.
    Off,
    /// ULP on.
    On,
}

/// `struct e1000_dev_spec_ich8lan` plus the bits of `adapter` the ICH code
/// consults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IchState {
    /// PCI device id (several workarounds key on specific I217/I218 ids).
    pub device: u16,
    /// Apply `e1000_kmrn_lock_loss_workaround_ich8lan()` (ICH8, module param on).
    pub kmrn_lock_loss_workaround_enabled: bool,
    /// K1 default from the NVM (`nvm_k1_enabled`), read at reset on PCH.
    pub nvm_k1_enabled: bool,
    /// Disable EEE (`eee_disable`).
    pub eee_disable: bool,
    /// Link partner's EEE ability as last read.
    pub eee_lp_ability: u16,
    /// ULP state.
    pub ulp_state: UlpState,
    /// `FLAG2_DISABLE_K1`.
    pub disable_k1: bool,
    /// The PCI LTR capability's `(max_snoop, max_nosnoop)` encodings the
    /// caller read from config space (`E1000_PCI_LTR_CAP_LPT`), for the
    /// platform clamp in `e1000_platform_pm_pch_lpt()`. `None` skips the
    /// clamp.
    pub ltr_max: Option<(u16, u16)>,
    /// `adapter->max_frame_size`, for the LTR computation.
    pub max_frame_size: u32,
    /// `WUFC.LNKC` is wanted (ULP WoL-on-link).
    pub wake_on_link: bool,
}

impl IchState {
    /// Defaults for `device`.
    #[must_use]
    pub const fn new(device: u16, max_frame_size: u32) -> Self {
        Self {
            device,
            kmrn_lock_loss_workaround_enabled: true,
            nvm_k1_enabled: false,
            eee_disable: false,
            eee_lp_ability: 0,
            ulp_state: UlpState::Unknown,
            disable_k1: false,
            ltr_max: None,
            max_frame_size,
            wake_on_link: false,
        }
    }

    /// The I217/I218 ids on which ULP is skipped
    /// (`e1000_enable_ulp_lpt_lp()`, `e1000_disable_ulp_lpt_lp()`).
    #[must_use]
    pub const fn ulp_excluded(&self) -> bool {
        matches!(
            self.device,
            dev_id::PCH_LPT_I217_LM
                | dev_id::PCH_LPT_I217_V
                | dev_id::PCH_I218_LM2
                | dev_id::PCH_I218_V2
        )
    }

    /// The I218 ids needing `e1000_k1_workaround_lpt_lp()`.
    #[must_use]
    pub const fn needs_k1_lpt_lp(&self) -> bool {
        matches!(
            self.device,
            dev_id::PCH_LPTLP_I218_LM
                | dev_id::PCH_LPTLP_I218_V
                | dev_id::PCH_I218_LM3
                | dev_id::PCH_I218_V3
        )
    }
}

// ----------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::MacType;
    use crate::regs::led;

    #[test]
    fn ltr_encoding() {
        // 26 KiB Rx, 1522 frame, 1000 Mb/s: (26*512*... ) rxa = 26*512 = 13312
        let (v, s) = ltr_encode(13312, 1522, 1000);
        assert_eq!((13312 - 1522) * 16, 188_640);
        assert_eq!(s, 2); // 188640 -> /32 = 5895 -> /32 = 185
        assert_eq!(v, 185);
        assert_eq!(ltr_decode(0x8B9), 185 * 1024);
        assert_eq!(ltr_encode(100, 1522, 10), (0, 0));
        assert_eq!(rar_count_from_wlock(0, 12), 12);
        assert_eq!(rar_count_from_wlock(1, 12), 1);
        assert_eq!(rar_count_from_wlock(5, 12), 6);
    }

    #[test]
    fn pch_leds() {
        // mode2 with LED0 link_up, LED1 link_up|invert, LED2 off-ish.
        let mode = led::LEDCTL_MODE_LINK_UP
            | ((led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT) << 5)
            | (0x7 << 10);
        assert_eq!(pch_led_value(mode, true), mode as u16);
        let no_link = pch_led_value(mode, false);
        assert_eq!(
            no_link & 0x1F,
            (led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT) as u16
        );
        assert_eq!((no_link >> 5) & 0x1F, led::LEDCTL_MODE_LINK_UP as u16);
        assert_eq!((no_link >> 10) & 0x1F, 0x7);
        let (m1, m2) = id_led_modes_pchlan(0, led::ID_LED_DEFAULT_ICH8LAN);
        // 0x1981: LED0 DEF1_DEF2(1), LED1 OFF1_ON2(8), LED2 OFF1_OFF2(9), LED3 DEF1_DEF2(1)
        assert_eq!(m1 & 0x1F, 0);
        assert_eq!(
            (m1 >> 5) & 0x1F,
            led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT
        );
        assert_eq!((m2 >> 5) & 0x1F, led::LEDCTL_MODE_LINK_UP);
        assert_eq!(
            (m2 >> 10) & 0x1F,
            led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT
        );
        assert!(flash_in_bar0(MacType::PchSpt) && !flash_in_bar0(MacType::PchLpt));
        let st = IchState::new(dev_id::PCH_LPT_I217_LM, 1522);
        assert!(st.ulp_excluded() && !st.needs_k1_lpt_lp());
        assert!(IchState::new(dev_id::PCH_LPTLP_I218_LM, 1522).needs_k1_lpt_lp());
    }
}
