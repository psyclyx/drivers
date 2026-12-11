//! Flow control: PAUSE advertisement and resolution (IEEE 802.3 Annex
//! 28B.3, Table 28B-3; Linux `include/linux/mii.h`
//! `mii_advertise_flowctrl()`, `mii_resolve_flowctrl_fdx()`, and the
//! Intel `e1000_config_fc_after_link_up()` family).

use crate::mii::{ADVERTISE_PAUSE_ASYM, ADVERTISE_PAUSE_CAP};

/// Which directions of 802.3x PAUSE are in effect.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum FcMode {
    /// Neither direction.
    #[default]
    None,
    /// Honour received PAUSE frames only.
    RxPause,
    /// Send PAUSE frames only.
    TxPause,
    /// Both directions.
    Full,
}

impl FcMode {
    /// Does this mode send PAUSE frames?
    #[inline]
    #[must_use]
    pub const fn tx_pause(self) -> bool {
        matches!(self, Self::TxPause | Self::Full)
    }

    /// Does this mode honour received PAUSE frames?
    #[inline]
    #[must_use]
    pub const fn rx_pause(self) -> bool {
        matches!(self, Self::RxPause | Self::Full)
    }

    /// The mode with the given directions.
    #[inline]
    #[must_use]
    pub const fn from_directions(rx: bool, tx: bool) -> Self {
        match (rx, tx) {
            (false, false) => Self::None,
            (true, false) => Self::RxPause,
            (false, true) => Self::TxPause,
            (true, true) => Self::Full,
        }
    }
}

/// `mii_advertise_flowctrl()`: the `PAUSE`/`ASM_DIR` bits of the
/// advertisement register (4) for a requested mode. Receive-only cannot
/// be advertised directly, so it advertises both bits; transmit-only
/// advertises `ASM_DIR` alone.
#[inline]
#[must_use]
pub const fn advertise(mode: FcMode) -> u16 {
    let mut adv = 0;
    if mode.rx_pause() {
        adv = ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM;
    }
    if mode.tx_pause() {
        adv ^= ADVERTISE_PAUSE_ASYM;
    }
    adv
}

/// `mii_resolve_flowctrl_fdx()`: Table 28B-3 for a full-duplex link,
/// from our advertisement `adv` (register 4) and the partner's ability
/// `lpa` (register 5).
#[inline]
#[must_use]
pub const fn resolve_ieee(adv: u16, lpa: u16) -> FcMode {
    if adv & lpa & ADVERTISE_PAUSE_CAP != 0 {
        FcMode::Full
    } else if adv & lpa & ADVERTISE_PAUSE_ASYM != 0 {
        if adv & ADVERTISE_PAUSE_CAP != 0 {
            FcMode::RxPause
        } else if lpa & ADVERTISE_PAUSE_CAP != 0 {
            FcMode::TxPause
        } else {
            FcMode::None
        }
    } else {
        FcMode::None
    }
}

/// Table 28B-3 as the Intel drivers apply it after autonegotiation
/// (`e1000e_config_fc_after_link_up()`, `igb_config_fc_after_link_up()`,
/// `igc_config_fc_after_link_up()`), which differs from [`resolve_ieee`]
/// in two places:
///
/// * both sides advertise symmetric PAUSE but we only *asked* for
///   receive (we advertised both bits because receive-only cannot be
///   advertised): receive only;
/// * the partner advertises nothing usable: still honour PAUSE frames
///   (receive) unless we asked for none or transmit-only, or
///   `strict_ieee` is set.
#[inline]
#[must_use]
pub const fn resolve(requested: FcMode, strict_ieee: bool, adv: u16, lpa: u16) -> FcMode {
    let adv_pause = adv & ADVERTISE_PAUSE_CAP != 0;
    let adv_asm = adv & ADVERTISE_PAUSE_ASYM != 0;
    let lp_pause = lpa & ADVERTISE_PAUSE_CAP != 0;
    let lp_asm = lpa & ADVERTISE_PAUSE_ASYM != 0;
    if adv_pause && lp_pause {
        if matches!(requested, FcMode::Full) {
            FcMode::Full
        } else {
            FcMode::RxPause
        }
    } else if !adv_pause && adv_asm && lp_pause && lp_asm {
        FcMode::TxPause
    } else if adv_pause && adv_asm && !lp_pause && lp_asm {
        FcMode::RxPause
    } else if matches!(requested, FcMode::None | FcMode::TxPause) || strict_ieee {
        FcMode::None
    } else {
        FcMode::RxPause
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn any_mode() -> impl Strategy<Value = FcMode> {
        prop_oneof![
            Just(FcMode::None),
            Just(FcMode::RxPause),
            Just(FcMode::TxPause),
            Just(FcMode::Full)
        ]
    }

    #[test]
    fn advertisement_matches_mii_h() {
        assert_eq!(advertise(FcMode::None), 0);
        assert_eq!(advertise(FcMode::Full), ADVERTISE_PAUSE_CAP);
        assert_eq!(
            advertise(FcMode::RxPause),
            ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM
        );
        assert_eq!(advertise(FcMode::TxPause), ADVERTISE_PAUSE_ASYM);
    }

    proptest! {
        /// Two ends advertising what they want resolve to compatible
        /// directions: whatever one sends, the other honours.
        #[test]
        fn ieee_resolution_is_consistent(a in any_mode(), b in any_mode()) {
            let (adv_a, adv_b) = (advertise(a), advertise(b));
            let ra = resolve_ieee(adv_a, adv_b);
            let rb = resolve_ieee(adv_b, adv_a);
            prop_assert_eq!(ra.tx_pause(), rb.rx_pause());
            prop_assert_eq!(ra.rx_pause(), rb.tx_pause());
        }

        /// Intel's resolution only adds receive-PAUSE over the standard,
        /// never transmit, and is `Full` exactly when both sides
        /// advertise PAUSE and we asked for `Full`.
        #[test]
        fn intel_resolution_extends_ieee(req in any_mode(), strict: bool, adv: u16, lpa: u16) {
            let r = resolve(req, strict, adv, lpa);
            let both = adv & lpa & ADVERTISE_PAUSE_CAP != 0;
            prop_assert_eq!(r == FcMode::Full, both && req == FcMode::Full);
            if r.tx_pause() {
                prop_assert!(resolve_ieee(adv, lpa).tx_pause());
            }
        }

        #[test]
        fn directions_roundtrip(rx: bool, tx: bool) {
            let m = FcMode::from_directions(rx, tx);
            prop_assert_eq!((m.rx_pause(), m.tx_pause()), (rx, tx));
        }
    }
}
