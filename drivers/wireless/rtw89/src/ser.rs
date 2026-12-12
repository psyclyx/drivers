//! System error recovery (Linux `ser.c`, `rtw89_ser_notify()`,
//! `rtw89_mac_get_err_status()`): the firmware's error codes, what each
//! means, and the recovery state machine, as a sync value.
//!
//! When the firmware halts it raises `HALT_C2H` and writes an error code
//! to `R_AX_HALT_C2H`. Level-1 errors (a DMAC fault the firmware can
//! recover from) run a handshake: the driver stops DMA and resets its
//! rings, tells the firmware (M2), the firmware recovers and answers (M3),
//! the driver lets it re-enable (M4), the firmware reports done (M5).
//! Anything else, or a handshake step that times out, is level 2: the whole
//! device is restarted (`ieee80211_restart_hw()`).
//!
//! Linux runs this from a work queue with an alarm timer. Here [`Ser`] is a
//! value: [`Ser::on_event`] (an error code, or a deadline that passed)
//! returns the [`Plan`] Linux's state handlers would execute, in order,
//! and the [`Escalation`] it amounts to. The controller performs the
//! register actions ([`Controller::ser_execute`](crate::ctrl::Controller::ser_execute));
//! the ring resets and queue stops are the caller's, because the rings are.

use hw::Instant;

/// `RTW89_ERROR_SCENARIO()`: the top nibble of a raw error.
#[inline]
#[must_use]
pub const fn scenario(err: u32) -> u32 {
    err >> 28
}

/// `MAC_AX_ERR_CPU_EXCEPTION`.
pub const ERR_CPU_EXCEPTION: u32 = 0x3000;
/// `MAC_AX_ERR_ASSERTION`.
pub const ERR_ASSERTION: u32 = 0x4000;
/// `MAC_AX_ERR_RXI300`.
pub const ERR_RXI300: u32 = 0x5000;
/// `MAC_AX_GET_ERR_MAX` (one past `ERR_RXI300`).
pub const GET_ERR_MAX: u32 = 0x5001;
/// `MAC_AX_ERR_L1_PREERR_DMAC` (pre-M0).
pub const ERR_L1_PREERR_DMAC: u32 = 0x999;
/// `MAC_AX_ERR_L1_ERR_DMAC` (M1).
pub const ERR_L1_ERR_DMAC: u32 = 0x1000;
/// `MAC_AX_ERR_L1_RESET_DISABLE_DMAC_DONE` (M3).
pub const ERR_L1_RESET_DISABLE_DMAC_DONE: u32 = 0x1001;
/// `MAC_AX_ERR_L1_RESET_RECOVERY_DONE` (M5).
pub const ERR_L1_RESET_RECOVERY_DONE: u32 = 0x1002;
/// `MAC_AX_ERR_L1_PROMOTE_TO_L2`.
pub const ERR_L1_PROMOTE_TO_L2: u32 = 0x1010;
/// `MAC_AX_ERR_L0_ERR_CMAC0`.
pub const ERR_L0_ERR_CMAC0: u32 = 0x0001;
/// `MAC_AX_ERR_L0_ERR_CMAC1`.
pub const ERR_L0_ERR_CMAC1: u32 = 0x0002;
/// `MAC_AX_ERR_L0_RESET_DONE`.
pub const ERR_L0_RESET_DONE: u32 = 0x0003;
/// `MAC_AX_ERR_L0_PROMOTE_TO_L1`.
pub const ERR_L0_PROMOTE_TO_L1: u32 = 0x0010;
/// `MAC_AX_ERR_L2_ERR_AH_DMA`: the first level-2 code.
pub const ERR_L2_ERR_AH_DMA: u32 = 0x2000;
/// `MAC_AX_ERR_L2_ERR_WDT_TIMEOUT_INT`: the firmware watchdog interrupt.
pub const ERR_L2_WDT_TIMEOUT: u32 = 0x2599;

/// `MAC_AX_ERR_L1_DISABLE_EN` (M2).
pub const SET_L1_DISABLE_EN: u32 = 0x0001;
/// `MAC_AX_ERR_L1_RCVY_EN` (M4).
pub const SET_L1_RCVY_EN: u32 = 0x0002;
/// `MAC_AX_ERR_L1_RESET_START_DMAC` (post-M0).
pub const SET_L1_RESET_START_DMAC: u32 = 0x000a;

/// `rtw89_mac_get_err_status()`'s folding of the scenario nibble into the
/// three crash codes.
#[inline]
#[must_use]
pub const fn fold_scenario(err: u32) -> u32 {
    match scenario(err) {
        2 => ERR_CPU_EXCEPTION,
        3 => ERR_ASSERTION,
        1 => ERR_RXI300,
        _ => err,
    }
}

/// `enum ser_evt` (the messages; `STATE_IN`/`OUT` are internal).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerEvent {
    /// `SER_EV_L1_RESET_PREPARE` (pre-M0).
    L1ResetPrepare,
    /// `SER_EV_L1_RESET` (M1).
    L1Reset,
    /// `SER_EV_DO_RECOVERY` (M3).
    DoRecovery,
    /// `SER_EV_MAC_RESET_DONE` (M5).
    MacResetDone,
    /// `SER_EV_L2_RESET`.
    L2Reset,
    /// `SER_EV_L2_RECFG_DONE`: the caller finished the restart.
    L2RecfgDone,
    /// `SER_EV_L2_RECFG_TIMEOUT`.
    L2RecfgTimeout,
    /// `SER_EV_M1_TIMEOUT`.
    M1Timeout,
    /// `SER_EV_M3_TIMEOUT`.
    M3Timeout,
    /// `SER_EV_FW_M5_TIMEOUT`.
    M5Timeout,
    /// `SER_EV_L0_RESET`: the firmware recovered a CMAC by itself.
    L0Reset,
}

/// `rtw89_ser_notify()`: the event an error code is; `None` for a code
/// SER does not recognize ("SER cannot recognize error").
#[must_use]
pub const fn classify(err: u32) -> Option<SerEvent> {
    match err {
        ERR_L1_PREERR_DMAC => Some(SerEvent::L1ResetPrepare),
        ERR_L1_ERR_DMAC | ERR_L0_PROMOTE_TO_L1 => Some(SerEvent::L1Reset),
        ERR_L1_RESET_DISABLE_DMAC_DONE => Some(SerEvent::DoRecovery),
        ERR_L1_RESET_RECOVERY_DONE => Some(SerEvent::MacResetDone),
        ERR_L0_ERR_CMAC0 | ERR_L0_ERR_CMAC1 | ERR_L0_RESET_DONE => Some(SerEvent::L0Reset),
        e if e == ERR_L1_PROMOTE_TO_L2 || (e >= ERR_L2_ERR_AH_DMA && e <= GET_ERR_MAX) => {
            Some(SerEvent::L2Reset)
        }
        _ => None,
    }
}

/// `enum ser_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerState {
    /// `SER_IDLE_ST`.
    Idle,
    /// `SER_L1_RESET_PRE_ST`: post-M0 sent, waiting for M1.
    L1ResetPre,
    /// `SER_RESET_TRX_ST`: DMA stopped, rings reset, M2 sent, waiting for M3.
    ResetTrx,
    /// `SER_DO_HCI_ST`: M4 sent, waiting for M5.
    DoHci,
    /// `SER_L2_RESET_ST`: the caller restarts the device.
    L2Reset,
}

/// One thing a state handler does, in Linux's order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerAction {
    /// `rtw89_hci_recovery_start()`: interrupts to the recovery masks
    /// ([`IntrMode::Recovery`](crate::irq::IntrMode::Recovery)).
    RecoveryStart,
    /// `rtw89_hci_recovery_complete()`: interrupts back to normal.
    RecoveryComplete,
    /// `hal_send_post_m0_event()`: `set_err_status(L1_RESET_START_DMAC)`.
    SendPostM0,
    /// `drv_stop_tx()`: the caller stops feeding TX rings.
    StopTx,
    /// `hal_stop_dma()`: `rtw89_pci_lv1rst_stop_dma_ax()`. If it fails,
    /// feed [`Ser::stop_dma_failed`] (Linux goes to level 2).
    StopDma,
    /// `drv_stop_rx()`: the caller stops polling RX.
    StopRx,
    /// `drv_trx_reset()`: `rtw89_pci_ops_reset()`: every ring's indexes
    /// back to the start, pending TX completed as dropped, ring registers
    /// reprogrammed.
    ResetRings,
    /// `hal_send_m2_event()`: `set_err_status(L1_DISABLE_EN)`.
    SendM2,
    /// `hal_send_m4_event()`: `set_err_status(L1_RCVY_EN)`.
    SendM4,
    /// `hal_enable_dma()`: `rtw89_pci_lv1rst_start_dma_ax()`.
    EnableDma,
    /// `drv_resume_rx()`.
    ResumeRx,
    /// `drv_resume_tx()`.
    ResumeTx,
    /// `hal_enable_err_imr()`: the MAC error masks back on (part of the
    /// MAC's `sys_init`, not this crate's; the caller's MAC does it).
    EnableErrImr,
    /// `ieee80211_restart_hw()`: tear down and bring the device up again,
    /// then feed [`SerEvent::L2RecfgDone`].
    RestartHw,
}

/// How far a recovery has escalated (what the caller must know).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing for the caller beyond the plan's actions.
    None,
    /// A level-1 handshake is in progress: the TX/RX rings are stopped
    /// and reset; the firmware is recovering the DMAC.
    L1,
    /// Level 2: restart the device (`ieee80211_restart_hw()`).
    L2,
}

/// The actions of one step, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    actions: [Option<SerAction>; 12],
    len: u8,
    /// What the step amounts to.
    pub escalation: Escalation,
}

impl Plan {
    const fn empty() -> Self {
        Self {
            actions: [None; 12],
            len: 0,
            escalation: Escalation::None,
        }
    }

    fn push(&mut self, a: SerAction) {
        if let Some(slot) = self.actions.get_mut(usize::from(self.len)) {
            *slot = Some(a);
            self.len += 1;
        }
    }

    /// The actions.
    pub fn actions(&self) -> impl Iterator<Item = SerAction> + '_ {
        self.actions[..usize::from(self.len)]
            .iter()
            .filter_map(|a| *a)
    }

    /// Does the plan contain `a`?
    #[must_use]
    pub fn contains(&self, a: SerAction) -> bool {
        self.actions().any(|x| x == a)
    }

    /// No actions.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// The recovery state machine (`struct rtw89_ser`'s state, alarm and counters).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ser {
    state: SerState,
    alarm: Option<(Instant, SerEvent)>,
    prehandle_l1: bool,
    timeout: core::time::Duration,
    l2_timeout: core::time::Duration,
    /// Level-1 recoveries started (`sw_cnt.l1`).
    pub l1_count: u32,
    /// Level-2 restarts (`sw_cnt.l2`).
    pub l2_count: u32,
}

impl Ser {
    /// Idle, with Linux's handshake bounds (`ser_set_alarm(ser, 1000, ..)`,
    /// `SER_RECFG_TIMEOUT`) given as `step` and `l2`.
    #[must_use]
    pub const fn new(step: core::time::Duration, l2: core::time::Duration) -> Self {
        Self {
            state: SerState::Idle,
            alarm: None,
            prehandle_l1: false,
            timeout: step,
            l2_timeout: l2,
            l1_count: 0,
            l2_count: 0,
        }
    }

    /// The state.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> SerState {
        self.state
    }

    /// When the pending handshake step times out, if one is pending.
    /// Timer-shaped: the caller calls [`on_deadline`](Self::on_deadline) then.
    #[inline]
    #[must_use]
    pub fn deadline(&self) -> Option<Instant> {
        self.alarm.map(|(at, _)| at)
    }

    /// `ser->prehandle_l1`: a pre-M0 was seen (sticky, as in Linux), so
    /// M2/M4 are written without raising the trigger.
    #[inline]
    #[must_use]
    pub const fn prehandle_l1(&self) -> bool {
        self.prehandle_l1
    }

    /// An error code from the firmware. `None` for an unrecognized code
    /// (nothing changes).
    pub fn on_error(&mut self, err: u32, now: Instant) -> Option<Plan> {
        classify(err).map(|ev| self.on_event(ev, now))
    }

    /// The deadline passed: deliver the alarm's event if it is due.
    pub fn on_deadline(&mut self, now: Instant) -> Option<Plan> {
        match self.alarm {
            Some((at, ev)) if now >= at => {
                self.alarm = None;
                Some(self.on_event(ev, now))
            }
            _ => None,
        }
    }

    /// `hal_stop_dma()` failed during [`SerAction::StopDma`]: Linux goes to
    /// level 2 at once.
    pub fn stop_dma_failed(&mut self, now: Instant) -> Plan {
        let mut p = Plan::empty();
        self.goto(SerState::L2Reset, now, &mut p);
        p.escalation = Escalation::L2;
        p
    }

    /// `ser_state_run()`: one event through the current state's handler.
    pub fn on_event(&mut self, ev: SerEvent, now: Instant) -> Plan {
        use SerEvent as E;
        use SerState as S;
        let mut p = Plan::empty();
        let next = match (self.state, ev) {
            (S::Idle, E::L1ResetPrepare) => Some(S::L1ResetPre),
            (S::Idle | S::L1ResetPre, E::L1Reset) => Some(S::ResetTrx),
            (S::Idle | S::L1ResetPre, E::L2Reset)
            | (S::L1ResetPre, E::M1Timeout)
            | (S::ResetTrx, E::M3Timeout)
            | (S::DoHci, E::M5Timeout) => Some(S::L2Reset),
            (S::ResetTrx, E::DoRecovery) => Some(S::DoHci),
            (S::DoHci, E::MacResetDone) => {
                p.push(SerAction::EnableErrImr);
                Some(S::Idle)
            }
            (S::L2Reset, E::L2RecfgDone | E::L2RecfgTimeout) => Some(S::Idle),
            _ => None,
        };
        if let Some(n) = next {
            self.goto(n, now, &mut p);
        }
        p.escalation = match self.state {
            S::Idle => Escalation::None,
            S::L2Reset => Escalation::L2,
            _ => Escalation::L1,
        };
        p
    }

    /// `ser_state_goto()`: the old state's `STATE_OUT`, then the new one's
    /// `STATE_IN`.
    fn goto(&mut self, to: SerState, now: Instant, p: &mut Plan) {
        if self.state == to {
            return;
        }
        // STATE_OUT
        match self.state {
            SerState::Idle => p.push(SerAction::RecoveryStart),
            SerState::ResetTrx => {
                self.alarm = None;
                p.push(SerAction::EnableDma);
                p.push(SerAction::ResumeRx);
                p.push(SerAction::ResumeTx);
            }
            SerState::L1ResetPre | SerState::DoHci | SerState::L2Reset => self.alarm = None,
        }
        self.state = to;
        // STATE_IN
        match to {
            SerState::Idle => p.push(SerAction::RecoveryComplete),
            SerState::L1ResetPre => {
                self.prehandle_l1 = true;
                p.push(SerAction::SendPostM0);
                self.alarm = Some((now + self.timeout, SerEvent::M1Timeout));
            }
            SerState::ResetTrx => {
                self.l1_count += 1;
                p.push(SerAction::StopTx);
                p.push(SerAction::StopDma);
                p.push(SerAction::StopRx);
                p.push(SerAction::ResetRings);
                p.push(SerAction::SendM2);
                self.alarm = Some((now + self.timeout, SerEvent::M3Timeout));
            }
            SerState::DoHci => {
                p.push(SerAction::SendM4);
                self.alarm = Some((now + self.timeout, SerEvent::M5Timeout));
            }
            SerState::L2Reset => {
                self.l2_count += 1;
                p.push(SerAction::RestartHw);
                self.alarm = Some((now + self.l2_timeout, SerEvent::L2RecfgTimeout));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use std::vec::Vec;

    fn t(ms: u64) -> Instant {
        Instant::from_nanos(ms * 1_000_000)
    }

    #[test]
    fn classification_matches_linux() {
        assert_eq!(classify(0x999), Some(SerEvent::L1ResetPrepare));
        assert_eq!(classify(0x1000), Some(SerEvent::L1Reset));
        assert_eq!(classify(0x0010), Some(SerEvent::L1Reset));
        assert_eq!(classify(0x1001), Some(SerEvent::DoRecovery));
        assert_eq!(classify(0x1002), Some(SerEvent::MacResetDone));
        assert_eq!(classify(0x0002), Some(SerEvent::L0Reset));
        assert_eq!(classify(0x1010), Some(SerEvent::L2Reset));
        assert_eq!(classify(ERR_ASSERTION), Some(SerEvent::L2Reset));
        assert_eq!(classify(ERR_L2_WDT_TIMEOUT), Some(SerEvent::L2Reset));
        assert_eq!(classify(0x7777), None);
        assert_eq!(fold_scenario(0x3000_0042), ERR_ASSERTION);
        assert_eq!(fold_scenario(0x2000_0000), ERR_CPU_EXCEPTION);
        assert_eq!(fold_scenario(0x1000_0000), ERR_RXI300);
        assert_eq!(fold_scenario(0x1000), 0x1000);
    }

    #[test]
    fn a_level_1_handshake() {
        let mut s = Ser::new(Duration::from_millis(1000), Duration::from_millis(1000));
        let p = s.on_error(ERR_L1_ERR_DMAC, t(0)).unwrap();
        let a: Vec<_> = p.actions().collect();
        assert_eq!(
            a,
            [
                SerAction::RecoveryStart,
                SerAction::StopTx,
                SerAction::StopDma,
                SerAction::StopRx,
                SerAction::ResetRings,
                SerAction::SendM2
            ]
        );
        assert_eq!(p.escalation, Escalation::L1);
        assert_eq!(s.deadline(), Some(t(1000)));
        let p = s.on_error(ERR_L1_RESET_DISABLE_DMAC_DONE, t(10)).unwrap();
        let a: Vec<_> = p.actions().collect();
        assert_eq!(
            a,
            [
                SerAction::EnableDma,
                SerAction::ResumeRx,
                SerAction::ResumeTx,
                SerAction::SendM4
            ]
        );
        let p = s.on_error(ERR_L1_RESET_RECOVERY_DONE, t(20)).unwrap();
        let a: Vec<_> = p.actions().collect();
        assert_eq!(a, [SerAction::EnableErrImr, SerAction::RecoveryComplete]);
        assert_eq!(p.escalation, Escalation::None);
        assert_eq!(
            (s.state(), s.deadline(), s.l1_count),
            (SerState::Idle, None, 1)
        );
    }

    #[test]
    fn a_missed_answer_escalates_to_level_2() {
        let mut s = Ser::new(Duration::from_millis(1000), Duration::from_millis(500));
        s.on_error(ERR_L1_ERR_DMAC, t(0)).unwrap();
        assert_eq!(s.on_deadline(t(999)), None);
        let p = s.on_deadline(t(1000)).unwrap();
        assert!(p.contains(SerAction::EnableDma) && p.contains(SerAction::RestartHw));
        assert_eq!(
            (p.escalation, s.state()),
            (Escalation::L2, SerState::L2Reset)
        );
        let p = s.on_event(SerEvent::L2RecfgDone, t(1100));
        assert!(p.contains(SerAction::RecoveryComplete));
        assert_eq!((s.state(), s.l2_count), (SerState::Idle, 1));
    }

    #[test]
    fn pre_m0_is_sticky_and_unknown_codes_change_nothing() {
        let mut s = Ser::new(Duration::from_millis(1000), Duration::from_millis(1000));
        assert!(s.on_error(0x7777, t(0)).is_none());
        let p = s.on_error(ERR_L1_PREERR_DMAC, t(0)).unwrap();
        assert!(p.contains(SerAction::SendPostM0) && s.prehandle_l1());
        s.on_error(ERR_L1_ERR_DMAC, t(1)).unwrap();
        assert_eq!(s.state(), SerState::ResetTrx);
        // An assertion while recovering the DMAC changes nothing (Linux's
        // RESET_TRX handler ignores L2_RESET).
        assert!(s.on_error(ERR_ASSERTION, t(2)).unwrap().is_empty());
    }
}
