//! Ordered regulator requests with explicit settling intervals.
//!
//! Each position names a [Level] provider. Raise earlier rails first and
//! lower them last. Use intermediate counts when other hardware must be
//! sequenced between supplies. Keep the same providers and ordering until
//! every request has been withdrawn.
//!
//! linux: dsi_pwr_enable_regulator in techpack/display/msm/dsi/dsi_pwr.c.

use crate::Level;
use core::time::Duration;
use hw::{Diag, Instant, Kind, Sleep, error::BusError, wait::delay};

/// Combine two types of vote in a single ordered array. Both variants
/// operate on the same transport. For example, a PMIC port can borrow
/// a shared bus while a GPIO-backed provider ignores it.
pub enum Either<A, C> {
    /// First type of provider.
    First(A),
    /// Second type of provider.
    Second(C),
}
impl<B: ?Sized, A: Level<B>, C: Level<B>> Level<B> for Either<A, C> {
    type Error = Kind;

    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        match self {
            Self::First(a) => a.level(b, h, level).await.map_err(|e| e.bus_kind()),
            Self::Second(c) => c.level(b, h, level).await.map_err(|e| e.bus_kind()),
        }
    }
}

/// One supply request with optional extra settling times.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Nonzero active vote in provider units.
    pub level: u16,
    /// Delay before applying the vote.
    pub before_on: Duration,
    /// Delay after the provider accepts the vote.
    pub after_on: Duration,
    /// Delay before withdrawal.
    pub before_off: Duration,
    /// Delay after withdrawal.
    pub after_off: Duration,
}

impl Step {
    /// A request with no extra settling time. Providers may impose their own delays.
    #[must_use]
    pub const fn new(level: u16) -> Self {
        Self {
            level,
            before_on: Duration::ZERO,
            after_on: Duration::ZERO,
            before_off: Duration::ZERO,
            after_off: Duration::ZERO,
        }
    }
}

/// Owns the requests for one consumer, including interrupted transitions.
pub struct Sequence<const N: usize> {
    steps: [Step; N],
    held: usize,
    pending: Pending,
}

// Recovery may not know when (or even whether) an interrupted provider
// raised the supply. Once it has confirmed the vote we know the deadline.
#[derive(Clone, Copy)]
enum Pending {
    Idle,
    Enabling,
    Settling(Instant),
    Releasing,
}

pub(crate) fn next(
    n: usize,
    held: usize,
    pending: bool,
    target: usize,
) -> Result<Option<(usize, bool)>, Kind> {
    if target > n || held > n || pending && target >= held {
        return Err(Kind::Invalid);
    }
    Ok(match target.cmp(&held) {
        core::cmp::Ordering::Equal => None,
        core::cmp::Ordering::Greater => Some((held, true)),
        core::cmp::Ordering::Less => Some((held - 1, false)),
    })
}

impl<const N: usize> Sequence<N> {
    /// Validate all requested levels and begin with every vote withdrawn.
    pub fn new(steps: [Step; N]) -> Result<Self, Kind> {
        if steps.iter().any(|s| s.level == 0) {
            return Err(Kind::Invalid);
        }
        Ok(Self {
            steps,
            held: 0,
            pending: Pending::Idle,
        })
    }

    /// Take responsibility for an already active, settled set of votes.
    /// The caller must have reconciled each provider with the live state.
    pub fn adopt(steps: [Step; N]) -> Result<Self, Kind> {
        Ok(Self {
            held: N,
            ..Self::new(steps)?
        })
    }

    /// Number of potentially active votes, including an interrupted step.
    #[must_use]
    pub const fn held(&self) -> usize {
        self.held
    }

    /// Whether the last request or its settling delay was interrupted.
    #[must_use]
    pub const fn pending(&self) -> bool {
        !matches!(self.pending, Pending::Idle)
    }

    /// Change the active prefix. Zero releases all votes.
    ///
    /// On failure or cancellation retain the providers. Reconcile any
    /// interrupted transport and shared managers before retrying. If
    /// [Self::pending] is set the next operation must reduce [Self::held].
    /// Use the same monotonic clock throughout. Interrupted enables finish
    /// their settling delay before withdrawal. An unconfirmed enable waits
    /// the full interval from recovery. The first withdrawal may repeat
    /// and must be idempotent.
    pub async fn set<B: ?Sized, V: Level<B>, H: Diag + Sleep + ?Sized>(
        &mut self,
        count: usize,
        votes: &mut [V; N],
        b: &mut B,
        h: &H,
    ) -> Result<(), Kind> {
        while let Some((i, on)) = next(N, self.held, self.pending(), count)? {
            let step = self.steps[i];
            match self.pending {
                Pending::Enabling => delay(h, step.after_on).await,
                Pending::Settling(until) => delay(h, until.since(h.now())).await,
                Pending::Idle | Pending::Releasing => {}
            }
            delay(h, if on { step.before_on } else { step.before_off }).await;
            self.held = i + 1;
            self.pending = if on {
                Pending::Enabling
            } else {
                Pending::Releasing
            };
            votes[i]
                .level(b, h, if on { step.level } else { 0 })
                .await
                .map_err(|e| e.bus_kind())?;
            if on && !step.after_on.is_zero() {
                self.pending = Pending::Settling(h.now() + step.after_on);
            }
            delay(h, if on { step.after_on } else { step.after_off }).await;
            self.held = i + usize::from(on);
            self.pending = Pending::Idle;
        }
        Ok(())
    }
}
