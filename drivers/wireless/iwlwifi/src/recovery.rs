//! What to do after a device error: Linux's restart escalation
//! (`iwl-trans.c` `iwl_trans_determine_restart_mode()`,
//! `iwl_trans_restart_wk()`) as a pure decision over a small history the
//! caller keeps.
//!
//! Linux runs this from a worker: it dumps the error, picks a mode from a
//! ladder indexed by how many errors happened recently, and performs it
//! (an op-mode software reset, a reprobe, a TOP reset, a PCI function or
//! product reset, or a delay). Here [`RestartHistory::escalate`] returns
//! the [`Escalation`] and the caller performs it: the transport can do a
//! software reset ([`Controller::stop_device`](crate::ctrl::Controller::stop_device)
//! then `start_fw`); everything above it is the bus owner's.

use core::time::Duration;

use hw::Instant;

/// `enum iwl_reset_mode`: the escalation ladder's rungs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Escalation {
    /// `IWL_RESET_MODE_SW_RESET`: stop the device, load the firmware again.
    SwReset,
    /// `IWL_RESET_MODE_REPROBE`: detach and attach the driver again.
    Reprobe,
    /// `IWL_RESET_MODE_TOP_RESET`: a software reset with the TOP reset
    /// flag in the periphery scratch (Sc and later, PE RFs).
    TopReset,
    /// `IWL_RESET_MODE_REMOVE_ONLY`: remove the function from the bus.
    RemoveOnly,
    /// `IWL_RESET_MODE_RESCAN`: remove and rescan.
    Rescan,
    /// `IWL_RESET_MODE_FUNC_RESET`: a PCI function-level reset.
    FuncReset,
    /// `IWL_RESET_MODE_PROD_RESET`: the platform's product reset (ACPI `_PRR`).
    ProdReset,
    /// `IWL_RESET_MODE_BACKOFF`: too many errors; wait
    /// [`RestartPolicy::backoff`] and decide again.
    Backoff,
}

/// `escalation_list_old`.
pub const LADDER_OLD: [Escalation; 5] = [
    Escalation::SwReset,
    Escalation::Reprobe,
    Escalation::Reprobe,
    Escalation::FuncReset,
    Escalation::ProdReset,
];

/// `escalation_list_top`.
pub const LADDER_TOP: [Escalation; 10] = [
    Escalation::SwReset,
    Escalation::Reprobe,
    Escalation::Reprobe,
    Escalation::FuncReset,
    Escalation::TopReset,
    Escalation::ProdReset,
    Escalation::TopReset,
    Escalation::ProdReset,
    Escalation::TopReset,
    Escalation::ProdReset,
];

/// The ladder's tunables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RestartPolicy {
    /// `IWL_TRANS_RESET_OK_TIME`: an error this long after the last one
    /// starts the ladder again.
    pub ok_time: Duration,
    /// `IWL_TRANS_RESET_DELAY`: how long [`Escalation::Backoff`] waits.
    pub backoff: Duration,
}

impl RestartPolicy {
    /// Linux's values (7 s; 2 minutes).
    pub const LINUX: Self = Self {
        ok_time: Duration::from_secs(7),
        backoff: Duration::from_secs(120),
    };
}

/// Why a restart is wanted (the members of `IWL_ERR_TYPE_*` the decision
/// reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    /// An ordinary error (`IWL_ERR_TYPE_IRQ`, `_NMI_FORCED`, a command
    /// timeout, ..).
    Error,
    /// A TOP fatal error asked for a TOP reset (`request_top_reset`).
    TopFatal,
    /// A TOP reset failed (`IWL_ERR_TYPE_TOP_RESET_FAILED`).
    TopResetFailed,
}

/// `struct iwl_trans_dev_restart_data`: what the caller keeps across
/// restarts of one device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RestartHistory {
    /// `restart_count`.
    pub count: u32,
    /// `last_error`.
    pub last_error: Option<Instant>,
    /// `backoff`: the last decision was [`Escalation::Backoff`].
    pub backoff: bool,
}

impl RestartHistory {
    /// `iwl_trans_determine_restart_mode()` (and `iwl_trans_inc_restart_count()`
    /// for a decision that is acted on): the next rung for an error at
    /// `now`. `top_supported` is `iwl_trans_is_top_reset_supported()`;
    /// `during_reset` says the error happened while recovering from the
    /// previous one (the minimum becomes a reprobe).
    pub fn escalate(
        &mut self,
        now: Instant,
        trigger: Trigger,
        top_supported: bool,
        during_reset: bool,
        policy: &RestartPolicy,
    ) -> Escalation {
        let mode = match trigger {
            Trigger::TopFatal if top_supported => Escalation::TopReset,
            Trigger::TopResetFailed | Trigger::TopFatal => Escalation::ProdReset,
            Trigger::Error => {
                let ladder: &[Escalation] = if top_supported {
                    &LADDER_TOP
                } else {
                    &LADDER_OLD
                };
                let min = if during_reset {
                    Escalation::Reprobe
                } else {
                    Escalation::SwReset
                };
                if !self.backoff
                    && self
                        .last_error
                        .is_some_and(|t| now.since(t) >= policy.ok_time)
                {
                    self.count = 0;
                }
                let mut index = self.count as usize;
                let mut pick = None;
                if index >= ladder.len() {
                    index = ladder.len() - 1;
                    if self.backoff {
                        self.backoff = false;
                    } else {
                        self.backoff = true;
                        pick = Some(Escalation::Backoff);
                    }
                }
                pick.unwrap_or(ladder[index].max(min))
            }
        };
        if mode != Escalation::Backoff {
            // linux: iwl_trans_inc_restart_count()
            self.count = self.count.saturating_add(1);
            self.last_error = Some(now);
        }
        mode
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::s;

    #[test]
    fn ladder_climbs_backs_off_and_resets() {
        use Escalation::*;
        let p = RestartPolicy::LINUX;
        let mut h = RestartHistory::default();
        let t0 = Instant::ZERO;
        let got: std::vec::Vec<_> = (0..7)
            .map(|i| h.escalate(t0 + s(i), Trigger::Error, false, false, &p))
            .collect();
        assert_eq!(
            got,
            [
                SwReset, Reprobe, Reprobe, FuncReset, ProdReset, Backoff, ProdReset
            ]
        );
        assert_eq!(
            h.escalate(t0 + s(7), Trigger::Error, false, false, &p),
            Backoff
        );
        // Quiet for longer than ok_time, outside a backoff: back to the bottom.
        h.backoff = false;
        assert_eq!(
            h.escalate(t0 + s(100), Trigger::Error, false, false, &p),
            SwReset
        );
        assert_eq!(
            h.escalate(t0 + s(101), Trigger::Error, false, true, &p),
            Reprobe
        );
        assert_eq!(
            h.escalate(t0 + s(102), Trigger::TopFatal, true, false, &p),
            TopReset
        );
        assert_eq!(
            h.escalate(t0 + s(103), Trigger::TopResetFailed, true, false, &p),
            ProdReset
        );
    }
}
