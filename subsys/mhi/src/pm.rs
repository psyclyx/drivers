//! The host's power-management state (`enum mhi_pm_state`, one bit per
//! state in `internal.h`), the transition table of `pm.c`
//! (`dev_state_transitions[]`, `mhi_tryset_pm_state()`) and the device
//! wake vote (`mhi_assert_dev_wake()`, `mhi_deassert_dev_wake()`), all
//! pure. Kani proves the table's properties in `src/proofs.rs`.

use core::fmt;

/// One `MHI_PM_*` state (a single bit), or a mask of them.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PmState(pub u32);

impl PmState {
    /// `MHI_PM_DISABLE`.
    pub const DISABLE: Self = Self(1 << 0);
    /// `MHI_PM_POR`: power-on reset, registers accessible.
    pub const POR: Self = Self(1 << 1);
    /// `MHI_PM_M0`.
    pub const M0: Self = Self(1 << 2);
    /// `MHI_PM_M2`.
    pub const M2: Self = Self(1 << 3);
    /// `MHI_PM_M3_ENTER`.
    pub const M3_ENTER: Self = Self(1 << 4);
    /// `MHI_PM_M3`.
    pub const M3: Self = Self(1 << 5);
    /// `MHI_PM_M3_EXIT`.
    pub const M3_EXIT: Self = Self(1 << 6);
    /// `MHI_PM_FW_DL_ERR`.
    pub const FW_DL_ERR: Self = Self(1 << 7);
    /// `MHI_PM_SYS_ERR_DETECT`.
    pub const SYS_ERR_DETECT: Self = Self(1 << 8);
    /// `MHI_PM_SYS_ERR_PROCESS`.
    pub const SYS_ERR_PROCESS: Self = Self(1 << 9);
    /// `MHI_PM_SYS_ERR_FAIL`.
    pub const SYS_ERR_FAIL: Self = Self(1 << 10);
    /// `MHI_PM_SHUTDOWN_PROCESS`.
    pub const SHUTDOWN_PROCESS: Self = Self(1 << 11);
    /// `MHI_PM_LD_ERR_FATAL_DETECT`.
    pub const LD_ERR_FATAL_DETECT: Self = Self(1 << 12);

    /// `to_mhi_pm_state_str()`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self.0 {
            0x1 => "DISABLE",
            0x2 => "POWER ON RESET",
            0x4 => "M0",
            0x8 => "M2",
            0x10 => "M?->M3",
            0x20 => "M3",
            0x40 => "M3->M0",
            0x80 => "Firmware Download Error",
            0x100 => "SYS ERROR Detect",
            0x200 => "SYS ERROR Process",
            0x400 => "SYS ERROR Failure",
            0x800 => "SHUTDOWN Process",
            0x1000 => "Linkdown or Error Fatal Detect",
            _ => "Invalid State",
        }
    }
    /// Do `self` and `m` share a bit?
    #[must_use]
    pub const fn any(self, m: Self) -> bool {
        self.0 & m.0 != 0
    }
    /// The union of two masks.
    #[must_use]
    pub const fn or(self, m: Self) -> Self {
        Self(self.0 | m.0)
    }

    /// `MHI_REG_ACCESS_VALID()`.
    #[must_use]
    pub const fn reg_access_valid(self) -> bool {
        self.0
            & (Self::POR.0
                | Self::M0.0
                | Self::M2.0
                | Self::M3_ENTER.0
                | Self::M3_EXIT.0
                | Self::SYS_ERR_DETECT.0
                | Self::SYS_ERR_PROCESS.0
                | Self::SYS_ERR_FAIL.0
                | Self::SHUTDOWN_PROCESS.0
                | Self::FW_DL_ERR.0)
            != 0
    }
    /// `MHI_PM_IN_ERROR_STATE()`.
    #[must_use]
    pub const fn in_error(self) -> bool {
        self.0 >= Self::FW_DL_ERR.0
    }
    /// `MHI_PM_IN_FATAL_STATE()`.
    #[must_use]
    pub const fn in_fatal(self) -> bool {
        self.0 == Self::LD_ERR_FATAL_DETECT.0
    }
    /// `MHI_EVENT_ACCESS_INVALID()`.
    #[must_use]
    pub const fn event_access_invalid(self) -> bool {
        self.0 == Self::DISABLE.0 || self.in_error()
    }
    /// `MHI_PM_IN_SUSPEND_STATE()`.
    #[must_use]
    pub const fn in_suspend(self) -> bool {
        self.0 & (Self::M3_ENTER.0 | Self::M3.0) != 0
    }
    /// `MHI_PM_FATAL_ERROR()`.
    #[must_use]
    pub const fn fatal_error(self) -> bool {
        self.0 == Self::FW_DL_ERR.0 || self.0 >= Self::SYS_ERR_FAIL.0
    }
    /// `MHI_WAKE_DB_CLEAR_VALID()` (and `MHI_WAKE_DB_FORCE_SET_VALID()`).
    #[must_use]
    pub const fn wake_db_clear_valid(self) -> bool {
        self.0 & (Self::M0.0 | Self::M2.0 | Self::M3_EXIT.0) != 0
    }
    /// `MHI_WAKE_DB_SET_VALID()`.
    #[must_use]
    pub const fn wake_db_set_valid(self) -> bool {
        self.0 & Self::M2.0 != 0
    }
}

impl fmt::Debug for PmState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

impl fmt::Display for PmState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// The doorbell access mask Linux defaults to (`mhi_register_controller()`:
/// `MHI_PM_M0 | MHI_PM_M2`): `MHI_DB_ACCESS_VALID()`.
pub const DB_ACCESS: PmState = PmState(PmState::M0.0 | PmState::M2.0);

/// `dev_state_transitions[]`: for each state (indexed by its bit), the
/// states it may move to.
pub const TRANSITIONS: [(PmState, PmState); 13] = {
    use PmState as P;
    const fn m(s: &[PmState]) -> PmState {
        let mut v = 0;
        let mut i = 0;
        while i < s.len() {
            v |= s[i].0;
            i += 1;
        }
        PmState(v)
    }
    [
        // L0 states
        (P::DISABLE, m(&[P::POR])),
        (
            P::POR,
            m(&[
                P::POR,
                P::DISABLE,
                P::M0,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
                P::FW_DL_ERR,
            ]),
        ),
        (
            P::M0,
            m(&[
                P::M0,
                P::M2,
                P::M3_ENTER,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
                P::FW_DL_ERR,
            ]),
        ),
        (
            P::M2,
            m(&[
                P::M0,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        (
            P::M3_ENTER,
            m(&[
                P::M3,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        (
            P::M3,
            m(&[P::M3_EXIT, P::SYS_ERR_DETECT, P::LD_ERR_FATAL_DETECT]),
        ),
        (
            P::M3_EXIT,
            m(&[
                P::M0,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        (
            P::FW_DL_ERR,
            m(&[
                P::FW_DL_ERR,
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        // L1 states
        (
            P::SYS_ERR_DETECT,
            m(&[
                P::SYS_ERR_PROCESS,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        (
            P::SYS_ERR_PROCESS,
            m(&[
                P::POR,
                P::SYS_ERR_FAIL,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        (
            P::SYS_ERR_FAIL,
            m(&[
                P::SYS_ERR_DETECT,
                P::SHUTDOWN_PROCESS,
                P::LD_ERR_FATAL_DETECT,
            ]),
        ),
        // L2 states
        (
            P::SHUTDOWN_PROCESS,
            m(&[P::DISABLE, P::LD_ERR_FATAL_DETECT]),
        ),
        // L3 states
        (
            P::LD_ERR_FATAL_DETECT,
            m(&[P::LD_ERR_FATAL_DETECT, P::DISABLE]),
        ),
    ]
};

/// `mhi_tryset_pm_state()`: the state after asking to move from `cur` to
/// `to` — `to` if the table allows it, `cur` otherwise (also when `cur`
/// is not a single known state).
#[must_use]
pub const fn tryset(cur: PmState, to: PmState) -> PmState {
    if cur.0 == 0 {
        return cur;
    }
    // find_last_bit()
    let index = 31 - cur.0.leading_zeros() as usize;
    if index >= TRANSITIONS.len() {
        return cur;
    }
    let (from, allowed) = TRANSITIONS[index];
    if from.0 != cur.0 || allowed.0 & to.0 == 0 {
        return cur;
    }
    to
}

/// The device wake vote: `dev_wake` and `wake_set` of `struct
/// mhi_controller`. Each method says whether to write the wake doorbell
/// (`Some(value)`) and never underflows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Wake {
    count: u32,
    set: bool,
}

impl Wake {
    /// No votes, doorbell clear.
    pub const NONE: Self = Self {
        count: 0,
        set: false,
    };

    /// Outstanding votes (`dev_wake`).
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.count
    }
    /// Is the doorbell asserted (`wake_set`)?
    #[must_use]
    pub const fn is_set(&self) -> bool {
        self.set
    }

    /// `mhi_assert_dev_wake(force)` in power state `pm`: `Some(1)` when the
    /// doorbell is to be written.
    #[must_use]
    pub const fn get(&mut self, force: bool, pm: PmState) -> Option<u64> {
        if !force && self.count > 0 {
            // atomic_add_unless(&dev_wake, 1, 0)
            self.count = self.count.saturating_add(1);
            return None;
        }
        self.count = self.count.saturating_add(1);
        let valid = if force {
            pm.wake_db_clear_valid()
        } else {
            self.count == 1 && pm.wake_db_set_valid()
        };
        if valid && !self.set {
            self.set = true;
            return Some(1);
        }
        None
    }

    /// `mhi_deassert_dev_wake(override)`: `Some(0)` when the doorbell is to
    /// be cleared.
    #[must_use]
    pub const fn put(&mut self, override_: bool, pm: PmState) -> Option<u64> {
        // atomic_add_unless(&dev_wake, -1, 1)
        if self.count != 1 {
            self.count = self.count.saturating_sub(1);
            return None;
        }
        self.count = 0;
        if pm.wake_db_clear_valid() && !override_ && self.set {
            self.set = false;
            return Some(0);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_table() {
        assert_eq!(tryset(PmState::DISABLE, PmState::POR), PmState::POR);
        assert_eq!(tryset(PmState::DISABLE, PmState::M0), PmState::DISABLE);
        assert_eq!(tryset(PmState::POR, PmState::M0), PmState::M0);
        assert_eq!(tryset(PmState::M3, PmState::M0), PmState::M3);
        assert_eq!(tryset(PmState::SYS_ERR_PROCESS, PmState::POR), PmState::POR);
        assert_eq!(tryset(PmState(0x3), PmState::DISABLE), PmState(0x3));
        assert!(PmState::SYS_ERR_DETECT.in_error() && !PmState::M3_EXIT.in_error());
        assert!(PmState::FW_DL_ERR.fatal_error() && !PmState::SYS_ERR_DETECT.fatal_error());
    }

    #[test]
    fn wake_votes_in_m0() {
        let mut w = Wake::NONE;
        assert_eq!(w.get(true, PmState::M0), Some(1));
        assert_eq!(w.get(false, PmState::M0), None);
        assert_eq!(w.put(false, PmState::M0), None);
        assert_eq!(w.put(false, PmState::M0), Some(0));
        assert_eq!(w.put(false, PmState::M0), None);
        assert_eq!(w.count(), 0);
        // Not forced, in M0: counted but no doorbell (only M2 sets it).
        assert_eq!(w.get(false, PmState::M0), None);
        assert_eq!(w.put(false, PmState::M0), None);
    }

    proptest! {
        /// The doorbell value alternates 1, 0, 1, .. and matches `is_set`.
        #[test]
        fn wake_alternates(ops in proptest::collection::vec((any::<bool>(), any::<bool>(), 0usize..13), 0..200)) {
            let mut w = Wake::NONE;
            let mut last = 0;
            for (get, flag, pm) in ops {
                let pm = PmState(1 << pm);
                let r = if get { w.get(flag, pm) } else { w.put(flag, pm) };
                if let Some(v) = r {
                    prop_assert_ne!(v, last);
                    last = v;
                }
                prop_assert_eq!(w.is_set(), last == 1);
            }
        }

        /// `tryset` returns either `cur` or `to`, and `to` only per the table.
        #[test]
        fn tryset_is_table(a in 0usize..13, b in 0usize..13) {
            let (cur, to) = (PmState(1 << a), PmState(1 << b));
            let r = tryset(cur, to);
            prop_assert!(r == cur || r == to);
            prop_assert_eq!(r == to && to != cur, TRANSITIONS[a].1.any(to) && to != cur);
        }
    }
}
