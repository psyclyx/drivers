//! linux: gs_panel_normal_mode_work, cm4_normal_mode_work,
//! cm4_set_self_refresh, cm4_commit_done and cm4_update_disp_therm.

use super::{Controller, Group, Link, Rate, Result, State};
use core::time::Duration;
use dsi::Dsi;
use hw::{Diag, Instant, Kind, Sleep, error::BusError, lifecycle::enter};
use thermal::{Connection, Sensor};

/// Safe service points for CM4 burn-in compensation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermalEvent {
    /// Timer while actively scanning. Mark a request for the next
    /// commit or transition to self-refresh. No bus operation.
    Active,
    /// At entry to self-refresh or a timer while already idle. Send
    /// only temperature commands, leaving DBI and ACL untouched.
    SelfRefresh,
    /// Frame completion. Also perform the ordinary [`Controller::commit`]
    /// for this measured refresh rate.
    Commit(Rate),
}

/// Result of one service call. Sensor failures leave the panel running.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermalOutcome {
    /// No normal-mode scan. No measurement attempted.
    Inactive,
    /// No pending measurement.
    NotDue,
    /// A measurement is due at the next safe boundary.
    Pending,
    /// The provider could not supply a fresh reading. Retry at the
    /// next interval after any required provider recovery.
    Unavailable(Kind),
    /// Fresh measurement and confirmed compensation.
    Measured {
        /// Fresh temperature in millidegrees Celsius.
        milli_c: i32,
        /// Whole-degree compensation code sent to the panel.
        code: u8,
        /// True if this measurement required a DSI command.
        changed: bool,
    },
}

/// Only a request crosses a frame boundary. A measurement never does.
#[derive(Default, Debug)]
pub(super) struct Work {
    deadline: Option<Instant>,
    pending: bool,
    code: Option<u8>,
}
impl Work {
    pub(super) fn arm(&mut self, now: Instant, period: Duration) {
        self.deadline.get_or_insert(now + period);
    }
    fn due(&mut self, now: Instant, period: Duration) -> bool {
        if self.deadline.is_some_and(|deadline| now >= deadline) {
            self.pending = true;
            self.deadline = Some(now + period);
        }
        self.pending
    }
}

impl Controller {
    /// Normal-mode timer deadline on the host clock. Recheck after a
    /// link transition, backlight settle, blank, wake or reset.
    #[must_use]
    pub const fn next_temperature(&self) -> Option<Instant> {
        if matches!(self.state, State::Running) {
            self.temperature.deadline
        } else {
            None
        }
    }
    /// True if a timer has requested a measurement at a safe boundary.
    #[must_use]
    pub const fn temperature_pending(&self) -> bool {
        matches!(self.state, State::Running) && self.temperature.pending
    }
    /// Last confirmed compensation in the current normal-mode session.
    #[must_use]
    pub const fn temperature_code(&self) -> Option<u8> {
        if matches!(self.state, State::Running) {
            self.temperature.code
        } else {
            None
        }
    }

    pub(super) async fn compensate<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        link: &mut Link<'_, B, H>,
        milli_c: i32,
    ) -> Result<()> {
        let value = self.cfg.revision.compensation(milli_c);
        if self.temperature.code != Some(value) {
            let mut commands = Group::empty();
            commands.at(3, &[0x67, value])?;
            link.group(&commands).await?;
            self.temperature.code = Some(value);
        }
        self.temperature.pending = false;
        Ok(())
    }

    /// Service the periodic work or a frame boundary. No waiting for
    /// the timer occurs in this method. Invoke [`ThermalEvent::Active`]
    /// or [`ThermalEvent::SelfRefresh`] at [`Self::next_temperature`].
    /// Use [`ThermalEvent::Commit`] instead of a separate [`Self::commit`]
    /// for each frame. A late timer coalesces into one measurement.
    ///
    /// While waiting on the sensor, cancellation keeps the request due
    /// and the panel unchanged. Recover the provider before retrying.
    /// A failed or interrupted DSI commit needs the ordinary panel reset.
    /// Blanking, sleep and low-power scan invalidate pending work and
    /// cached compensation.
    pub async fn service_temperature<
        B: Dsi + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Sensor<T> + ?Sized,
        T: ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        input: Connection<'_, P, T>,
        event: ThermalEvent,
    ) -> Result<ThermalOutcome> {
        if let ThermalEvent::Commit(rate) = event {
            self.check_rate(rate)?;
        }
        if self.state != State::Running {
            return Ok(ThermalOutcome::Inactive);
        }
        let due = self.temperature.due(h.now(), self.cfg.timeouts.normal_work);
        if !due || event == ThermalEvent::Active {
            if let ThermalEvent::Commit(rate) = event {
                self.commit(b, h, rate, None).await?;
            }
            return Ok(if due {
                ThermalOutcome::Pending
            } else {
                ThermalOutcome::NotDue
            });
        }
        let prior = self.temperature.code;
        let sample = input.provider.temperature(input.bus, h).await;
        if let ThermalEvent::Commit(rate) = event {
            self.commit(b, h, rate, sample.ok()).await?;
        } else if let Ok(t) = sample {
            let settings = self.active()?;
            enter(h, &mut self.state, State::Changing);
            let result = self.compensate(&mut Link::new(b, h, self.cfg), t).await;
            self.commit_state(h, settings, result)?;
        }
        Ok(match sample {
            Ok(milli_c) => {
                let code = self.cfg.revision.compensation(milli_c);
                ThermalOutcome::Measured {
                    milli_c,
                    code,
                    changed: prior != Some(code),
                }
            }
            Err(error) => {
                self.temperature.pending = false;
                ThermalOutcome::Unavailable(error.bus_kind())
            }
        })
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn request_never_early_or_lost_on_a_late_tick() {
        let start = Instant::from_nanos(kani::any());
        let now = Instant::from_nanos(kani::any());
        let period = Duration::from_nanos(u64::from(kani::any::<u32>()) + 1);
        let mut work = Work::default();
        work.arm(start, period);
        let first = work.deadline.unwrap();
        work.arm(now, period);
        assert_eq!(work.deadline, Some(first));
        let due = work.due(now, period);
        assert_eq!(due, now >= first);
        assert!(work.deadline.unwrap() >= first);
        if due {
            assert!(work.due(now, period));
        }
    }
}
