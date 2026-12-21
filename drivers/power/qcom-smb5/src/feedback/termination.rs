//! Optional SMB5 post-termination input suspend workaround.
//! linux: smb5-lib.c, smblib_eval_chg_termination and
//! smblib_chg_termination_work. A slow BATFET transition in supplemental
//! mode can admit additional charge after hardware termination.
//!
//! Install one policy per pack. On charger state changes, detach and at
//! each returned deadline, stop any secondary and supply a fresh gauge
//! sample to [`Controller::monitor_termination`]. Retain the same controller
//! through suspend. The host schedules wakeups and arbitrates other limits.
//! The workaround only suspends inputs. Withdrawal of its vote requires
//! independent requalification before the host can resume an input.
use crate::{
    Controller, Invalid, Phase, Result,
    error::bus,
    io::checked,
    regs::{CHG_STATUS, CMD_IL, RT_STS},
    secondary::combine,
};
use core::time::Duration;
use hw::{Diag, Instant, Sleep, time::s};
use spmi::Spmi;

/// Host-selected timing and counter thresholds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// First observation and normal recheck interval.
    pub entry: Duration,
    /// Recheck interval on detected overshoot.
    pub exit: Duration,
    /// Withdraw the vote below this increase relative to the reference,
    /// in basis points of the reference.
    pub release_bp: u16,
    /// Vote to suspend above this relative increase when voltage also rises.
    pub suspend_bp: u16,
    /// Treat a single upward counter movement greater than this absolute
    /// number of SOC basis points as a new gauge estimate.
    pub jump_bp: u16,
}
impl Policy {
    /// Thresholds and relative alarm intervals used by the Linux worker.
    pub const LINUX: Self = Self {
        entry: s(300),
        exit: s(60),
        release_bp: 50,
        suspend_bp: 75,
        jump_bp: 100,
    };
    fn valid(self) -> bool {
        !self.entry.is_zero()
            && !self.exit.is_zero()
            && self.release_bp < self.suspend_bp
            && self.suspend_bp <= 10_000
            && self.jump_bp > 0
    }
}

/// Gauge data from a single pack and counter generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gauge {
    /// Real SOC without display smoothing, 0..=100.
    pub percent: u8,
    /// Continuous coulomb counter in basis points of learned capacity.
    /// Can exceed 10,000. Reject invalid and nonpositive values at full.
    pub counter_bp: i32,
    /// Current learned full capacity in microamp-hours.
    pub learned_uah: u32,
    /// Latest battery voltage in microvolts.
    pub battery_uv: u32,
    /// Authorized pack float ceiling in microvolts.
    pub float_uv: u32,
}

/// Current workaround votes. These exclude all other suspend reasons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decision {
    /// Schedule the next wakeup on the same monotonic clock.
    pub next: Option<Instant>,
    /// Keep USB input suspended.
    pub usb: bool,
    /// Keep DC input suspended.
    pub dc: bool,
    /// At least one requested suspend has not been confirmed. Retry
    /// [`Controller::finish_termination`] after draining the adapter.
    pub pending: bool,
}
impl Decision {
    const IDLE: Self = Self {
        next: None,
        usb: false,
        dc: false,
        pending: false,
    };
    pub(crate) const fn held(self) -> bool {
        self.usb || self.dc
    }
}

#[derive(Clone, Copy)]
struct Reference {
    counter: u32,
    last: u32,
    learned_uah: u32,
    battery_uv: u32,
}
pub(crate) const fn threshold(counter: u32, increase: u16) -> u64 {
    // DIV_ROUND_CLOSEST on positive inputs without overflowing a 32-bit product.
    (counter as u64 * (10_000 + increase as u64) + 5000) / 10_000
}
pub(crate) struct Monitor {
    policy: Option<Policy>,
    reference: Option<Reference>,
    pub(crate) vote: Decision,
}
impl Monitor {
    pub(crate) const OFF: Self = Self {
        policy: None,
        reference: None,
        vote: Decision::IDLE,
    };
    pub(crate) fn available(&self) -> Result<()> {
        if self.vote.held() {
            Err(Invalid::Conflict.into())
        } else {
            Ok(())
        }
    }
    fn update(&mut self, now: Instant, active: bool, usb: bool, dc: bool, g: Gauge) -> Result<()> {
        let policy = self.policy.ok_or(Invalid::State)?;
        if g.percent > 100 {
            return Err(Invalid::Range.into());
        }
        if !active || !(usb || dc) || g.percent < 100 {
            self.reference = None;
            self.vote = Decision::IDLE;
            return Ok(());
        }
        if g.counter_bp <= 0 || g.learned_uah == 0 || g.battery_uv == 0 || g.float_uv == 0 {
            return Err(Invalid::Range.into());
        }
        let next = *self
            .vote
            .next
            .get_or_insert(now.saturating_add(policy.entry));
        let mut suspend = self.vote.held();
        if now >= next {
            let count = g.counter_bp.cast_unsigned();
            let sample = Reference {
                counter: count,
                last: count,
                learned_uah: g.learned_uah,
                battery_uv: g.battery_uv,
            };
            let r = self.reference.get_or_insert(sample);
            if r.learned_uah != g.learned_uah {
                *r = sample;
            }
            if count.saturating_sub(r.last) > u32::from(policy.jump_bp) {
                r.counter = count;
            }
            r.last = count;
            let mut interval = policy.entry;
            if u64::from(count) < threshold(r.counter, policy.release_bp) {
                suspend = false;
            } else if u64::from(count) > threshold(r.counter, policy.suspend_bp)
                && g.battery_uv > r.battery_uv
                && g.battery_uv > g.float_uv
            {
                suspend = true;
                interval = policy.exit;
            }
            self.vote.next = Some(now.saturating_add(interval));
        }
        // Recheck both attached inputs if a source changes during a hold.
        self.vote.usb = suspend && usb;
        self.vote.dc = suspend && dc;
        self.vote.pending = suspend;
        Ok(())
    }
}

impl Controller {
    /// Opt in to post-termination monitoring, replace the policy or pass
    /// None to remove it. A live vote cannot be discarded this way.
    pub fn set_termination_guard(&mut self, policy: Option<Policy>) -> Result<()> {
        if self.termination.policy == policy {
            return Ok(());
        }
        self.termination.available()?;
        if policy.is_some_and(|p| !p.valid()) {
            return Err(Invalid::Range.into());
        }
        self.termination = Monitor {
            policy,
            ..Monitor::OFF
        };
        Ok(())
    }
    /// Pending and confirmed input votes, or None if monitoring is off.
    pub const fn termination_vote(&self) -> Option<Decision> {
        if self.termination.policy.is_some() {
            Some(self.termination.vote)
        } else {
            None
        }
    }
    /// Observe hardware termination and the connected inputs. Withhold
    /// this call during a source transition. Drain any interrupted
    /// suspend with [`Self::finish_termination`] before a fresh sample.
    /// After suspending a negotiated QC input, release its adapter with
    /// [`crate::qc::Link::release`] before resuming monitoring.
    pub async fn monitor_termination<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gauge: Gauge,
    ) -> Result<Decision> {
        let p = self.exclusive()?;
        if self.termination.policy.is_none() || self.termination.vote.pending {
            return Err(Invalid::State.into());
        }
        let usb = p.usb.byte(b, h, RT_STS).await.map_err(bus)? & 16 != 0;
        let dc = p.dc.byte(b, h, RT_STS).await.map_err(bus)? & 16 != 0;
        let phase = Phase::decode(p.charger.byte(b, h, CHG_STATUS).await.map_err(bus)?);
        self.termination
            .update(h.now(), phase == Phase::Terminated, usb, dc, gauge)?;
        self.finish_termination(b, h).await
    }
    /// Retry each unconfirmed input suspension. A failure on one path
    /// still allows a cutoff attempt on the other. No resume writes.
    pub async fn finish_termination<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Decision> {
        let p = self.active()?;
        let vote = self.termination_vote().ok_or(Invalid::State)?;
        if vote.pending {
            // Withdraw the measured budget before the first USB transfer.
            // Explicit release keeps ownership until the source returns to 5 V.
            if vote.usb && self.negotiated().is_some() {
                self.qc.interrupt(h);
            }
            let mut result = Ok(());
            for (path, requested) in [(p.usb, vote.usb), (p.dc, vote.dc)] {
                if requested {
                    result = combine(result, checked(b, h, path, CMD_IL, 1, 1).await);
                }
            }
            result?;
            self.termination.vote.pending = false;
        }
        Ok(self.termination.vote)
    }
}
