//! Per-CPU thermal isolation. Linux cpu_isolate.c, cpu_isolate_hp_online,
//! cpu_isolate_hp_offline, cpu_isolate_set_cur_state and cpu_isolate_pm_notify.
//!
//! Serialize each CPU's cooling and hotplug callbacks. The host owns
//! scheduler operations, the online mask, and the suspend flag. Use a
//! separate instance for each CPU, and release the request before detach.
use crate::{Invalid, Result};

/// Work requested from the CPU owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Acquire one scheduler isolation reference.
    Isolate,
    /// Release only this thermal client's reference.
    Release,
    /// Retry a hotplug request that thermal isolation blocked.
    Online,
}

/// Thermal request, acquired scheduler reference and deferred online.
#[derive(Default, Debug)]
pub struct Cpu {
    requested: bool,
    held: bool,
    pending: bool,
}
impl Cpu {
    /// Begin without an isolation request or scheduler reference.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            requested: false,
            held: false,
            pending: false,
        }
    }
    /// Maximum cooling was requested, including when offline.
    #[must_use]
    pub const fn requested(&self) -> bool {
        self.requested
    }
    /// Whether thermal isolation owns a scheduler reference.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held
    }
    /// Publish a new thermal state. True indicates a change for the
    /// caller's maximum-state notifier. Follow with [Self::reconcile].
    #[inline]
    pub fn set(&mut self, state: u32) -> Result<bool> {
        if state > 1 {
            return Err(Invalid::Level(state).into());
        }
        let old = self.requested;
        self.requested = state != 0;
        Ok(old != self.requested)
    }
    /// Check before bringing this CPU online. During suspend, admit the
    /// CPU and apply any deferred isolation on resume.
    #[inline]
    pub fn allow_online(&mut self, suspended: bool) -> bool {
        let deny = self.requested && !suspended;
        self.pending |= deny;
        !deny
    }
    /// Select the next operation without changing ownership. Quiesce a
    /// departing CPU by calling with `online = false` during teardown.
    #[inline]
    #[must_use]
    pub const fn action(&self, online: bool, suspended: bool) -> Option<Action> {
        if self.held && (!online || !self.requested) {
            Some(Action::Release)
        } else if !suspended && online && self.requested && !self.held {
            Some(Action::Isolate)
        } else if !suspended && !online && !self.requested && self.pending {
            Some(Action::Online)
        } else {
            None
        }
    }
    /// Run one hotplug, suspend or thermal transition. Failures leave
    /// the operation retryable. No scheduler locks are acquired here.
    #[inline]
    pub fn reconcile<E>(
        &mut self,
        online: bool,
        suspended: bool,
        mut apply: impl FnMut(Action) -> core::result::Result<(), E>,
    ) -> core::result::Result<(), E> {
        if online {
            self.pending = false;
        }
        if let Some(action) = self.action(online, suspended) {
            apply(action)?;
            match action {
                Action::Isolate => self.held = true,
                Action::Release => self.held = false,
                Action::Online => self.pending = false,
            }
        }
        Ok(())
    }
}
