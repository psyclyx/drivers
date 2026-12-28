//! Noticing that a submission makes no progress, without a timer of its
//! own: [`Watchdog::look`] says when to look again.
//!
//! The chip's hang detector watches for a pipeline that stands still. It
//! does not see a stream that loops, nor a lost interrupt. This does
//! (`hangcheck_handler()`, `a6xx_progress()`).
use crate::fault::Progress;
use core::time::Duration;
use hw::time::{Instant, ms};

/// The policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Patience {
    /// Between looks at one submission.
    pub period: Duration,
    /// How many looks may find movement and wait on.
    pub extensions: u8,
}

impl Patience {
    /// 250 ms (`DRM_MSM_HANGCHECK_DEFAULT_PERIOD`, halved by
    /// `hangcheck_timer_reset()` where progress can be seen) and
    /// `DRM_MSM_HANGCHECK_PROGRESS_RETRIES`.
    pub const LINUX: Self = Self {
        period: ms(250),
        extensions: 3,
    };
}

/// What a look found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Nothing runs. Something may still wait to be collected, if its
    /// interrupt was lost. Look again after the next submission.
    Idle,
    /// Look again then.
    Wait(Instant),
    /// This submission has had its time. Recover.
    Hung(u64),
}

/// The state between looks. When the time has come, empty the queue with
/// [`poll`](crate::Queue::poll) first, whether an interrupt came or not, and
/// then look. Look after every submission too: a new submission at the head of the
/// ring starts afresh.
#[derive(Debug, Clone)]
pub struct Watchdog {
    patience: Patience,
    watched: Option<Watched>,
}

#[derive(Debug, Clone, Copy)]
struct Watched {
    seqno: u64,
    until: Instant,
    left: u8,
    last: Progress,
}

impl Watchdog {
    /// Nothing watched yet.
    #[must_use]
    pub const fn new(patience: Patience) -> Self {
        Self {
            patience,
            watched: None,
        }
    }

    /// Look at the submission at the head ([`Queue::running`]). `progress`
    /// reads the registers ([`Controller::progress`]) and is called only
    /// when a submission starts or its time is up. A stream decides for
    /// itself whether it moves, so movement buys a fixed number of
    /// extensions and no more.
    ///
    /// [`Queue::running`]: crate::Queue::running
    /// [`Controller::progress`]: crate::Controller::progress
    pub fn look<E>(
        &mut self,
        now: Instant,
        running: Option<u64>,
        progress: impl FnOnce() -> Result<Progress, E>,
    ) -> Result<Verdict, E> {
        let Some(seqno) = running else {
            self.watched = None;
            return Ok(Verdict::Idle);
        };
        let until = now.saturating_add(self.patience.period);
        let next = match self.watched {
            Some(w) if w.seqno == seqno => {
                if now < w.until {
                    return Ok(Verdict::Wait(w.until));
                }
                let last = progress()?;
                if last == w.last || w.left == 0 {
                    return Ok(Verdict::Hung(seqno));
                }
                Watched {
                    until,
                    left: w.left - 1,
                    last,
                    ..w
                }
            }
            _ => Watched {
                seqno,
                until,
                left: self.patience.extensions,
                last: progress()?,
            },
        };
        self.watched = Some(next);
        Ok(Verdict::Wait(next.until))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::Position;

    fn at(n: u32) -> Progress {
        let br = Position {
            ib1_left: n,
            ..Position::default()
        };
        Progress {
            br,
            ..Progress::default()
        }
    }
    fn look(w: &mut Watchdog, t: u64, run: Option<u64>, n: u32) -> Verdict {
        w.look::<()>(Instant::ZERO.saturating_add(ms(t)), run, || Ok(at(n)))
            .unwrap()
    }
    fn wait(t: u64) -> Verdict {
        Verdict::Wait(Instant::ZERO.saturating_add(ms(t)))
    }

    #[test]
    fn a_still_submission_hangs_after_one_period() {
        let mut w = Watchdog::new(Patience::LINUX);
        assert_eq!(look(&mut w, 0, None, 0), Verdict::Idle);
        assert_eq!(look(&mut w, 0, Some(1), 5), wait(250));
        assert_eq!(look(&mut w, 249, Some(1), 9), wait(250));
        assert_eq!(look(&mut w, 250, Some(1), 5), Verdict::Hung(1));
        // It stays hung until somebody acts.
        assert_eq!(look(&mut w, 250, Some(1), 5), Verdict::Hung(1));
    }

    #[test]
    fn a_loop_runs_out_of_extensions_and_real_progress_does_not() {
        let mut w = Watchdog::new(Patience::LINUX);
        for i in 0..4 {
            assert_eq!(
                look(&mut w, i * 250, Some(1), i as u32),
                wait((i + 1) * 250)
            );
        }
        assert_eq!(look(&mut w, 1000, Some(1), 99), Verdict::Hung(1));
        for i in 0..100 {
            assert_eq!(look(&mut w, 1000 + i, Some(2 + i), 0), wait(1250 + i));
        }
    }
}
