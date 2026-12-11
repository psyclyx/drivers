//! The doubling poll Linux uses where a function may take seconds to
//! answer (`pci_bus_wait_rrs()`, `pci_dev_wait()`,
//! `pci_wait_for_pending()`): look, sleep `poll`, look, sleep twice as
//! long, and so on until [`Bound::limit`]. `hw::wait::until` polls at a
//! fixed interval, which over a 60 s bound would make 60 000
//! configuration reads where Linux makes 16.
//!
//! Like the `hw::wait` functions, the deadline is measured on
//! [`Clock::now`](hw::Clock::now) (never by adding up sleeps), the last
//! sleep is cut short at the deadline so the function gets its final look
//! exactly at the bound, and the outcome is reported as
//! [`Event::Waited`] to an observing caller.

use core::time::Duration;

use hw::event::{Event, Outcome};
use hw::wait::{Bound, Waited};
use hw::{Diag, Label, Sleep, Timeout};

/// Poll `probe` (handed the time waited so far) until it returns `Some`,
/// sleeping `bound.poll`, then twice that, and so on, for at most
/// `bound.limit`.
pub(crate) async fn backoff<H, W, T>(
    hal: &H,
    what: W,
    bound: Bound,
    mut probe: impl FnMut(Duration) -> Option<T>,
) -> Result<T, Waited<W>>
where
    H: Sleep + Diag + ?Sized,
    W: Label,
{
    let start = hal.now();
    let deadline = bound.deadline(start);
    let mut delay = bound.poll;
    loop {
        let now = hal.now();
        if let Some(v) = probe(now.since(start)) {
            report(hal, &what, bound, now.since(start), Outcome::Ready);
            return Ok(v);
        }
        if now >= deadline {
            report(
                hal,
                &what,
                bound,
                now.since(start),
                Outcome::TimedOut { last: None },
            );
            return Err(Waited::TimedOut {
                what,
                timeout: Timeout::new(bound.limit),
            });
        }
        let (sleep, next) = step(delay, deadline.since(now));
        hal.sleep(sleep).await;
        delay = next;
    }
}

/// One step of the schedule: sleep `delay` (cut to what is left of the
/// bound), then double it (saturating).
#[inline]
#[must_use]
pub(crate) fn step(delay: Duration, remaining: Duration) -> (Duration, Duration) {
    (delay.min(remaining), delay.saturating_mul(2))
}

#[inline]
fn report<H: Diag + ?Sized, W: Label>(
    hal: &H,
    what: &W,
    bound: Bound,
    elapsed: Duration,
    outcome: Outcome,
) {
    if hal.events_enabled() {
        hal.event(&Event::Waited {
            device: W::DEVICE,
            what: what.name(),
            bound,
            elapsed,
            outcome,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::ms;

    /// Linux's `pci_wait_for_pending()`: looks at 0, 100, 300 and 700 ms.
    #[test]
    fn schedule_matches_linux() {
        let bound = Bound::new(ms(700), ms(100));
        let (mut t, mut d) = (Duration::ZERO, bound.poll);
        let mut looks = std::vec![t];
        while t < bound.limit {
            let (s, n) = step(d, bound.limit.saturating_sub(t));
            t += s;
            d = n;
            looks.push(t);
        }
        assert_eq!(looks, [ms(0), ms(100), ms(300), ms(700)]);
        // The RRS bound: 1, 2, 4 .. ms, the last cut to land on 60 s.
        let bound = Bound::new(ms(60_000), ms(1));
        let (mut t, mut d, mut n) = (Duration::ZERO, bound.poll, 0);
        while t < bound.limit {
            let (s, next) = step(d, bound.limit.saturating_sub(t));
            t += s;
            d = next;
            n += 1;
        }
        assert_eq!((t, n), (bound.limit, 16));
    }
}
