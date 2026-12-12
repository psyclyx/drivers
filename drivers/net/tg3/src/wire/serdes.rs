//! 1000BASE-X as `tg3.c` speaks it, as pure functions: the PAUSE bits of a
//! 1000BASE-X advertisement (`tg3_advert_flowctrl_1000X()`,
//! `tg3_resolve_flowctrl_1000X()`), and the software clause-37
//! autonegotiation of TBI SerDes ports without hardware autonegotiation
//! (`tg3_fiber_aneg_smachine()`, driven by `fiber_autoneg()`).
//!
//! [`Aneg::step`] is one tick of Linux's state machine with its register
//! accesses turned into data: it takes what `MAC_STATUS`/`MAC_RX_AUTO_NEG`
//! said (the received configuration word, or `None` for idles) and
//! returns what to do to `MAC_TX_AUTO_NEG` and `MAC_MODE_SEND_CONFIGS`.
//! The control path ([`crate::serdes`]) does the accesses.

use eth::mii::{ADVERTISE_1000XPAUSE, ADVERTISE_1000XPSE_ASYM};
use eth::pause::FcMode;

/// `tg3_advert_flowctrl_1000X()`: the `ADVERTISE_1000XPAUSE` /
/// `ADVERTISE_1000XPSE_ASYM` bits for a requested PAUSE mode.
#[inline]
#[must_use]
pub const fn advert_flowctrl_1000x(fc: FcMode) -> u16 {
    match (fc.tx_pause(), fc.rx_pause()) {
        (true, true) => ADVERTISE_1000XPAUSE,
        (true, false) => ADVERTISE_1000XPSE_ASYM,
        (false, true) => ADVERTISE_1000XPAUSE | ADVERTISE_1000XPSE_ASYM,
        (false, false) => 0,
    }
}

/// `tg3_resolve_flowctrl_1000X()`: the PAUSE directions from our and the
/// partner's 1000BASE-X advertisements.
#[inline]
#[must_use]
pub const fn resolve_flowctrl_1000x(lcl: u16, rmt: u16) -> FcMode {
    if lcl & rmt & ADVERTISE_1000XPAUSE != 0 {
        FcMode::Full
    } else if lcl & rmt & ADVERTISE_1000XPSE_ASYM != 0 {
        // linux: "if (lcladv & ADVERTISE_1000XPAUSE) cap = FLOW_CTRL_RX;
        // if (rmtadv & ADVERTISE_1000XPAUSE) cap = FLOW_CTRL_TX;"
        if rmt & ADVERTISE_1000XPAUSE != 0 {
            FcMode::TxPause
        } else if lcl & ADVERTISE_1000XPAUSE != 0 {
            FcMode::RxPause
        } else {
            FcMode::None
        }
    } else {
        FcMode::None
    }
}

/// `ANEG_CFG_*`: the bits of a clause-37 configuration word as
/// `MAC_TX_AUTO_NEG`/`MAC_RX_AUTO_NEG` hold it.
#[allow(missing_docs)]
pub mod cfg {
    pub const NP: u32 = 0x0000_0080;
    pub const ACK: u32 = 0x0000_0040;
    pub const RF2: u32 = 0x0000_0020;
    pub const RF1: u32 = 0x0000_0010;
    pub const PS2: u32 = 0x0000_0001;
    pub const PS1: u32 = 0x0000_8000;
    pub const HD: u32 = 0x0000_4000;
    pub const FD: u32 = 0x0000_2000;
    pub const INVAL: u32 = 0x0000_1f06;
}

/// `MR_*`: what the state machine learned (`struct tg3_fiber_aneginfo`'s `flags`).
#[allow(missing_docs)]
pub mod mr {
    pub const AN_ENABLE: u32 = 0x0000_0001;
    pub const RESTART_AN: u32 = 0x0000_0002;
    pub const AN_COMPLETE: u32 = 0x0000_0004;
    pub const PAGE_RX: u32 = 0x0000_0008;
    pub const NP_LOADED: u32 = 0x0000_0010;
    pub const TOGGLE_TX: u32 = 0x0000_0020;
    pub const LP_ADV_FULL_DUPLEX: u32 = 0x0000_0040;
    pub const LP_ADV_HALF_DUPLEX: u32 = 0x0000_0080;
    pub const LP_ADV_SYM_PAUSE: u32 = 0x0000_0100;
    pub const LP_ADV_ASYM_PAUSE: u32 = 0x0000_0200;
    pub const LP_ADV_REMOTE_FAULT1: u32 = 0x0000_0400;
    pub const LP_ADV_REMOTE_FAULT2: u32 = 0x0000_0800;
    pub const LP_ADV_NEXT_PAGE: u32 = 0x0000_1000;
    pub const TOGGLE_RX: u32 = 0x0000_2000;
    pub const NP_RX: u32 = 0x0000_4000;
    pub const LINK_OK: u32 = 0x8000_0000;
}

/// `ANEG_STATE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum State {
    Unknown,
    AnEnable,
    RestartInit,
    Restart,
    DisableLinkOk,
    AbilityDetectInit,
    AbilityDetect,
    AckDetectInit,
    AckDetect,
    CompleteAckInit,
    CompleteAck,
    IdleDetectInit,
    IdleDetect,
    LinkOk,
    NextPageWaitInit,
    NextPageWait,
}

/// `ANEG_STATE_SETTLE_TIME`: ticks a state waits for the partner to settle.
pub const SETTLE_TIME: u32 = 10_000;
/// `fiber_autoneg()`'s tick limit (`while (++tick < 195000)`, a microsecond apart).
pub const MAX_TICKS: u32 = 195_000;

/// What one tick returned (`ANEG_OK`, `ANEG_DONE`, `ANEG_TIMER_ENAB`,
/// `ANEG_FAILED`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ret {
    /// `ANEG_OK`: keep ticking.
    Ok,
    /// `ANEG_DONE`.
    Done,
    /// `ANEG_TIMER_ENAB`: keep ticking (a settle timer runs).
    Timer,
    /// `ANEG_FAILED`.
    Failed,
}

/// The register writes a tick asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Out {
    /// `tw32(MAC_TX_AUTO_NEG, word)` and set `MAC_MODE_SEND_CONFIGS` (then
    /// `udelay(40)`).
    Send(u32),
    /// Clear `MAC_MODE_SEND_CONFIGS` (then `udelay(40)`).
    Idle,
}

/// `struct tg3_fiber_aneginfo`: the state machine's state, one per
/// autonegotiation run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub struct Aneg {
    pub state: State,
    pub flags: u32,
    pub link_time: u32,
    pub cur_time: u32,
    pub ability_match_cfg: u32,
    pub ability_match_count: u32,
    pub ability_match: bool,
    pub idle_match: bool,
    pub ack_match: bool,
    pub txconfig: u32,
    pub rxconfig: u32,
}

impl Aneg {
    /// `fiber_autoneg()`'s start: `MR_AN_ENABLE`, state unknown.
    #[must_use]
    pub const fn start() -> Self {
        Self {
            state: State::Unknown,
            flags: mr::AN_ENABLE,
            link_time: 0,
            cur_time: 0,
            ability_match_cfg: 0,
            ability_match_count: 0,
            ability_match: false,
            idle_match: false,
            ack_match: false,
            txconfig: 0,
            rxconfig: 0,
        }
    }

    fn clear_matches(&mut self) {
        self.ability_match_cfg = 0;
        self.ability_match_count = 0;
        self.ability_match = false;
        self.idle_match = false;
        self.ack_match = false;
    }

    /// One tick of `tg3_fiber_aneg_smachine()`. `rx` is `MAC_RX_AUTO_NEG`
    /// when `MAC_STATUS_RCVD_CFG` is set, `None` when idles arrive.
    /// `flowctrl` is our 1000BASE-X PAUSE advertisement
    /// ([`advert_flowctrl_1000x`]).
    pub fn step(&mut self, rx: Option<u32>, flowctrl: u16) -> (Ret, Option<Out>) {
        if matches!(self.state, State::Unknown) {
            self.rxconfig = 0;
            self.link_time = 0;
            self.cur_time = 0;
            self.clear_matches();
        }
        self.cur_time = self.cur_time.wrapping_add(1);

        let rx_cfg = if let Some(w) = rx {
            if w == self.ability_match_cfg {
                self.ability_match_count = self.ability_match_count.saturating_add(1);
                if self.ability_match_count > 1 {
                    self.ability_match = true;
                    self.ability_match_cfg = w;
                }
            } else {
                self.ability_match_cfg = w;
                self.ability_match = false;
                self.ability_match_count = 0;
            }
            self.ack_match = w & cfg::ACK != 0;
            self.idle_match = false;
            w
        } else {
            self.idle_match = true;
            self.ability_match_cfg = 0;
            self.ability_match_count = 0;
            self.ability_match = false;
            self.ack_match = false;
            0
        };
        self.rxconfig = rx_cfg;

        let mut ret = Ret::Ok;
        let mut out = None;
        // The C switch falls through UNKNOWN -> AN_ENABLE, RESTART_INIT ->
        // RESTART and ACK_DETECT_INIT -> ACK_DETECT; each `fall` is one.
        let mut fall = true;
        while fall {
            fall = false;
            match self.state {
                State::Unknown => {
                    if self.flags & (mr::AN_ENABLE | mr::RESTART_AN) != 0 {
                        self.state = State::AnEnable;
                    }
                    // linux: fallthrough into ANEG_STATE_AN_ENABLE's body.
                    self.an_enable();
                }
                State::AnEnable => self.an_enable(),
                State::RestartInit => {
                    self.link_time = self.cur_time;
                    self.flags &= !mr::NP_LOADED;
                    self.txconfig = 0;
                    out = Some(Out::Send(0));
                    ret = Ret::Timer;
                    self.state = State::Restart;
                    fall = true;
                }
                State::Restart => {
                    if self.cur_time.wrapping_sub(self.link_time) > SETTLE_TIME {
                        self.state = State::AbilityDetectInit;
                    } else {
                        ret = Ret::Timer;
                    }
                }
                State::DisableLinkOk => ret = Ret::Done,
                State::AbilityDetectInit => {
                    self.flags &= !mr::TOGGLE_TX;
                    self.txconfig = cfg::FD;
                    if flowctrl & ADVERTISE_1000XPAUSE != 0 {
                        self.txconfig |= cfg::PS1;
                    }
                    if flowctrl & ADVERTISE_1000XPSE_ASYM != 0 {
                        self.txconfig |= cfg::PS2;
                    }
                    out = Some(Out::Send(self.txconfig));
                    self.state = State::AbilityDetect;
                }
                State::AbilityDetect => {
                    if self.ability_match && self.rxconfig != 0 {
                        self.state = State::AckDetectInit;
                    }
                }
                State::AckDetectInit => {
                    self.txconfig |= cfg::ACK;
                    out = Some(Out::Send(self.txconfig));
                    self.state = State::AckDetect;
                    fall = true;
                }
                State::AckDetect => {
                    if self.ack_match {
                        if (self.rxconfig & !cfg::ACK) == (self.ability_match_cfg & !cfg::ACK) {
                            self.state = State::CompleteAckInit;
                        } else {
                            self.state = State::AnEnable;
                        }
                    } else if self.ability_match && self.rxconfig == 0 {
                        self.state = State::AnEnable;
                    }
                }
                State::CompleteAckInit => {
                    if self.rxconfig & cfg::INVAL != 0 {
                        ret = Ret::Failed;
                    } else {
                        self.complete_ack_init();
                        ret = Ret::Timer;
                    }
                }
                State::CompleteAck => {
                    if self.ability_match && self.rxconfig == 0 {
                        self.state = State::AnEnable;
                    } else if self.cur_time.wrapping_sub(self.link_time) > SETTLE_TIME {
                        if self.flags & mr::LP_ADV_NEXT_PAGE == 0
                            || (self.txconfig & cfg::NP == 0 && self.flags & mr::NP_RX == 0)
                        {
                            self.state = State::IdleDetectInit;
                        } else {
                            ret = Ret::Failed;
                        }
                    }
                }
                State::IdleDetectInit => {
                    self.link_time = self.cur_time;
                    out = Some(Out::Idle);
                    self.state = State::IdleDetect;
                    ret = Ret::Timer;
                }
                State::IdleDetect => {
                    if self.ability_match && self.rxconfig == 0 {
                        self.state = State::AnEnable;
                    } else if self.cur_time.wrapping_sub(self.link_time) > SETTLE_TIME {
                        // linux: "XXX another gem from the Broadcom driver :("
                        self.state = State::LinkOk;
                    }
                }
                State::LinkOk => {
                    self.flags |= mr::AN_COMPLETE | mr::LINK_OK;
                    ret = Ret::Done;
                }
                // linux: "??? unimplemented"
                State::NextPageWaitInit | State::NextPageWait => {}
            }
        }
        (ret, out)
    }

    /// `ANEG_STATE_AN_ENABLE`'s body.
    fn an_enable(&mut self) {
        self.flags &= !(mr::AN_COMPLETE | mr::PAGE_RX);
        if self.flags & mr::AN_ENABLE != 0 {
            self.link_time = 0;
            self.cur_time = 0;
            self.clear_matches();
            self.state = State::RestartInit;
        } else {
            self.state = State::DisableLinkOk;
        }
    }

    /// `ANEG_STATE_COMPLETE_ACK_INIT`'s body: decode the partner's word.
    fn complete_ack_init(&mut self) {
        self.flags &= !(mr::LP_ADV_FULL_DUPLEX
            | mr::LP_ADV_HALF_DUPLEX
            | mr::LP_ADV_SYM_PAUSE
            | mr::LP_ADV_ASYM_PAUSE
            | mr::LP_ADV_REMOTE_FAULT1
            | mr::LP_ADV_REMOTE_FAULT2
            | mr::LP_ADV_NEXT_PAGE
            | mr::TOGGLE_RX
            | mr::NP_RX);
        let r = self.rxconfig;
        let map = [
            (cfg::FD, mr::LP_ADV_FULL_DUPLEX),
            (cfg::HD, mr::LP_ADV_HALF_DUPLEX),
            (cfg::PS1, mr::LP_ADV_SYM_PAUSE),
            (cfg::PS2, mr::LP_ADV_ASYM_PAUSE),
            (cfg::RF1, mr::LP_ADV_REMOTE_FAULT1),
            (cfg::RF2, mr::LP_ADV_REMOTE_FAULT2),
            (cfg::NP, mr::LP_ADV_NEXT_PAGE),
        ];
        for (bit, flag) in map {
            if r & bit != 0 {
                self.flags |= flag;
            }
        }
        self.link_time = self.cur_time;
        self.flags ^= mr::TOGGLE_TX;
        if r & 0x0008 != 0 {
            self.flags |= mr::TOGGLE_RX;
        }
        if r & cfg::NP != 0 {
            self.flags |= mr::NP_RX;
        }
        self.flags |= mr::PAGE_RX;
        self.state = State::CompleteAck;
    }

    /// `fiber_autoneg()`'s verdict once the machine stopped with `ret`:
    /// done with a complete negotiation, link or the partner's full
    /// duplex.
    #[must_use]
    pub const fn succeeded(&self, ret: Ret) -> bool {
        matches!(ret, Ret::Done)
            && self.flags & (mr::AN_COMPLETE | mr::LINK_OK | mr::LP_ADV_FULL_DUPLEX) != 0
    }

    /// `tg3_setup_fiber_by_hand()`'s advertisements after a successful
    /// run: ours from `txconfig`, the partner's from the `MR_LP_*` flags,
    /// as 1000BASE-X `ADVERTISE_*`/`LPA_*` bits.
    #[must_use]
    pub const fn advertisements(&self) -> (u16, u16) {
        let mut lcl = 0;
        let mut rmt = 0;
        if self.txconfig & cfg::PS1 != 0 {
            lcl |= ADVERTISE_1000XPAUSE;
        }
        if self.txconfig & cfg::PS2 != 0 {
            lcl |= ADVERTISE_1000XPSE_ASYM;
        }
        if self.flags & mr::LP_ADV_SYM_PAUSE != 0 {
            rmt |= eth::mii::LPA_1000XPAUSE;
        }
        if self.flags & mr::LP_ADV_ASYM_PAUSE != 0 {
            rmt |= eth::mii::LPA_1000XPAUSE_ASYM;
        }
        (lcl, rmt)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// A clause-37 partner: sends its ability word until it has seen ours
    /// twice, then acknowledges, and goes idle once we do.
    struct Partner {
        word: u32,
        seen: u32,
        idle: bool,
    }

    impl Partner {
        fn rx(&mut self, sending: Option<u32>) -> Option<u32> {
            match sending {
                Some(w) if w != 0 => {
                    self.seen += 1;
                    self.idle = false;
                }
                None if self.seen > 0 => self.idle = true,
                _ => {}
            }
            if self.idle {
                None
            } else if self.seen >= 2 {
                Some(self.word | cfg::ACK)
            } else {
                Some(self.word)
            }
        }
    }

    fn run(partner_word: u32, fc: FcMode) -> (Aneg, Ret, u32) {
        let mut a = Aneg::start();
        let mut p = Partner {
            word: partner_word,
            seen: 0,
            idle: false,
        };
        let mut sending: Option<u32> = None;
        let mut ret = Ret::Failed;
        let mut tick = 0;
        loop {
            tick += 1;
            if tick >= MAX_TICKS {
                break;
            }
            let rx = p.rx(sending);
            let (r, out) = a.step(rx, advert_flowctrl_1000x(fc));
            match out {
                Some(Out::Send(w)) => sending = Some(w),
                Some(Out::Idle) => sending = None,
                None => {}
            }
            ret = r;
            if matches!(r, Ret::Done | Ret::Failed) {
                break;
            }
        }
        (a, ret, tick)
    }

    #[test]
    fn negotiates_with_a_partner() {
        let (a, ret, ticks) = run(cfg::FD | cfg::PS1, FcMode::Full);
        assert_eq!(ret, Ret::Done);
        assert!(a.succeeded(ret));
        assert_eq!(a.state, State::LinkOk);
        assert!(a.flags & mr::LP_ADV_FULL_DUPLEX != 0);
        assert!(a.flags & mr::LP_ADV_SYM_PAUSE != 0);
        // Three settle periods.
        assert!(ticks > 3 * SETTLE_TIME && ticks < 4 * SETTLE_TIME);
        let (lcl, rmt) = a.advertisements();
        assert_eq!(resolve_flowctrl_1000x(lcl, rmt), FcMode::Full);
    }

    #[test]
    fn an_invalid_partner_word_fails() {
        let (_, ret, _) = run(cfg::FD | 0x0002, FcMode::Full);
        assert_eq!(ret, Ret::Failed);
    }

    #[test]
    fn no_partner_times_out() {
        let mut a = Aneg::start();
        let mut ret = Ret::Ok;
        for _ in 1..MAX_TICKS {
            ret = a.step(None, 0).0;
            if matches!(ret, Ret::Done | Ret::Failed) {
                break;
            }
        }
        assert!(!a.succeeded(ret));
        assert_eq!(a.state, State::AbilityDetect);
    }

    #[test]
    fn flowctrl_1000x_matches_linux() {
        assert_eq!(advert_flowctrl_1000x(FcMode::Full), ADVERTISE_1000XPAUSE);
        assert_eq!(
            advert_flowctrl_1000x(FcMode::RxPause),
            ADVERTISE_1000XPAUSE | ADVERTISE_1000XPSE_ASYM
        );
        assert_eq!(
            advert_flowctrl_1000x(FcMode::TxPause),
            ADVERTISE_1000XPSE_ASYM
        );
        assert_eq!(advert_flowctrl_1000x(FcMode::None), 0);
        let both = ADVERTISE_1000XPAUSE | ADVERTISE_1000XPSE_ASYM;
        assert_eq!(resolve_flowctrl_1000x(both, both), FcMode::Full);
        assert_eq!(
            resolve_flowctrl_1000x(both, ADVERTISE_1000XPSE_ASYM),
            FcMode::RxPause
        );
        assert_eq!(
            resolve_flowctrl_1000x(ADVERTISE_1000XPSE_ASYM, both),
            FcMode::TxPause
        );
        assert_eq!(resolve_flowctrl_1000x(0, both), FcMode::None);
    }

    fn any_mode() -> impl Strategy<Value = FcMode> {
        prop_oneof![
            Just(FcMode::None),
            Just(FcMode::RxPause),
            Just(FcMode::TxPause),
            Just(FcMode::Full)
        ]
    }

    proptest! {
        /// Two ends advertising what they want resolve to a mode neither
        /// asked to be without: we never transmit PAUSE unless we
        /// advertised a willingness to, and the resolution is the one the
        /// IEEE table gives for the same bits in a copper advertisement.
        #[test]
        fn resolution_agrees_with_copper(a in any_mode(), b in any_mode()) {
            let lcl = advert_flowctrl_1000x(a);
            let rmt = advert_flowctrl_1000x(b);
            // The 1000BASE-X PAUSE bits sit at the copper bits' positions
            // shifted by 3 (`0x80` vs `0x400`, `0x100` vs `0x800`).
            let ieee = eth::pause::resolve_ieee(lcl << 3, rmt << 3);
            prop_assert_eq!(resolve_flowctrl_1000x(lcl, rmt), ieee);
        }

        /// Any partner word without invalid bits, PAUSE combination and
        /// full duplex negotiates to link and decodes back.
        #[test]
        fn any_valid_partner_links(ps1: bool, ps2: bool, hd: bool, fc in any_mode()) {
            let mut w = cfg::FD;
            if ps1 { w |= cfg::PS1; }
            if ps2 { w |= cfg::PS2; }
            if hd { w |= cfg::HD; }
            let (a, ret, _) = run(w, fc);
            prop_assert!(a.succeeded(ret));
            prop_assert_eq!(a.flags & mr::LP_ADV_SYM_PAUSE != 0, ps1);
            prop_assert_eq!(a.flags & mr::LP_ADV_ASYM_PAUSE != 0, ps2);
            prop_assert_eq!(a.flags & mr::LP_ADV_HALF_DUPLEX != 0, hd);
        }
    }
}
