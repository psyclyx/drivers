//! What a queue that is waiting on a sync object waits for.
//!
//! The firmware evaluates the waits of groups on slots. For the others the
//! host must: it is the only one who can bring them back.

use crate::iface::CsStatusWait;

/// The comparison of a sync wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Condition {
    /// Until the object is at most the value.
    AtMost,
    /// Until the object is above the value.
    Above,
    /// Until the object is at least the value.
    AtLeast,
}

/// One recorded wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncWait {
    /// Address of the object in the group's space. The stream chose it:
    /// check it before reading.
    pub va: u64,
    /// The value compared with.
    pub value: u64,
    /// The comparison.
    pub condition: Condition,
    /// Is the object 64 bits wide?
    pub wide: bool,
}

impl SyncWait {
    /// From the status words. linux: `cs_slot_sync_queue_state_locked()`
    #[must_use]
    pub const fn new(status: CsStatusWait, va: u64, low: u32, high: u32) -> Self {
        let wide = status.is_set(CsStatusWait::SYNC_WAIT_SIZE);
        Self {
            va,
            value: low as u64 | if wide { (high as u64) << 32 } else { 0 },
            // linux: anything but GT is LE. kbase also has GE.
            condition: match status.get(CsStatusWait::SYNC_WAIT_CONDITION) {
                CsStatusWait::CONDITION_GT => Condition::Above,
                CsStatusWait::CONDITION_GE => Condition::AtLeast,
                _ => Condition::AtMost,
            },
            wide,
        }
    }

    /// Would the wait end if the object read `observed`?
    /// linux: `panthor_queue_eval_syncwait()`
    #[must_use]
    pub const fn over(&self, observed: u64) -> bool {
        let v = if self.wide {
            observed
        } else {
            observed as u32 as u64
        };
        match self.condition {
            Condition::AtMost => v <= self.value,
            Condition::Above => v > self.value,
            Condition::AtLeast => v >= self.value,
        }
    }
}
