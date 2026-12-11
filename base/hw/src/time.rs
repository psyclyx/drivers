//! Time: the [`Instant`] every clock reports, the `const` duration
//! constructors a `Timeouts::LINUX` table reads as, and [`Deadline`], the
//! ready-made [`Sleep::Delay`](crate::hal::Sleep::Delay) for an embedder
//! that polls its futures itself.
//!
//! ```
//! use core::time::Duration;
//! use hw::time::{ms, s, us};
//!
//! // A `Timeouts` table reads as a table.
//! const READY: Duration = s(5);
//! const POLL: Duration = us(100);
//! assert_eq!(READY, Duration::from_secs(5));
//! assert_eq!(ms(1), Duration::from_micros(1000));
//! # let _ = POLL;
//! ```

use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};
use core::time::Duration;

use crate::hal::Clock;

/// A point on the caller's monotonic clock, in nanoseconds.
///
/// One concrete type keeps every driver's timeout arithmetic identical and
/// lets the simulator drive time deterministically. A `u64` of nanoseconds
/// lasts 584 years.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Instant(u64);

impl Instant {
    /// The clock's origin.
    pub const ZERO: Self = Self(0);

    /// From nanoseconds since the clock's origin.
    #[inline(always)]
    #[must_use]
    pub const fn from_nanos(ns: u64) -> Self {
        Self(ns)
    }
    /// Nanoseconds since the clock's origin.
    #[inline(always)]
    #[must_use]
    pub const fn as_nanos(self) -> u64 {
        self.0
    }
    /// Time elapsed since `earlier`, saturating at zero if `earlier` is later.
    #[inline(always)]
    #[must_use]
    pub const fn since(self, earlier: Self) -> Duration {
        Duration::from_nanos(self.0.saturating_sub(earlier.0))
    }
    /// `self + d`, saturating at the end of time.
    #[inline(always)]
    #[must_use]
    pub const fn saturating_add(self, d: Duration) -> Self {
        let ns = d.as_nanos();
        let ns = if ns > u64::MAX as u128 {
            u64::MAX
        } else {
            ns as u64
        };
        Self(self.0.saturating_add(ns))
    }
}

impl core::ops::Add<Duration> for Instant {
    type Output = Self;
    #[inline(always)]
    fn add(self, d: Duration) -> Self {
        self.saturating_add(d)
    }
}

impl core::ops::Sub<Instant> for Instant {
    type Output = Duration;
    #[inline(always)]
    fn sub(self, earlier: Instant) -> Duration {
        self.since(earlier)
    }
}

/// `n` seconds.
#[inline(always)]
#[must_use]
pub const fn s(n: u64) -> Duration {
    Duration::from_secs(n)
}
/// `n` milliseconds.
#[inline(always)]
#[must_use]
pub const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
/// `n` microseconds.
#[inline(always)]
#[must_use]
pub const fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}
/// `n` nanoseconds.
#[inline(always)]
#[must_use]
pub const fn ns(n: u64) -> Duration {
    Duration::from_nanos(n)
}

/// A future that is `Pending` until `clock` reaches a deadline.
///
/// This is the [`Sleep::Delay`](crate::hal::Sleep::Delay) for an embedder
/// with no timer service: a boot loop that polls its bring-up futures
/// round-robin ([`exec::Task`](crate::exec::Task)) between other work, or
/// a microkernel server that re-polls on every message. Each poll reads
/// the clock once and never blocks.
///
/// It does not register a timer. Before returning `Pending` it calls
/// `wake_by_ref` on the context's waker, so under a real executor it is
/// re-polled promptly (a busy yield) rather than never; an embedder with a
/// timer service should name its own timer type as `Delay` instead.
///
/// ```
/// use core::pin::pin;
/// use core::task::Poll;
/// use hw::exec::step;
/// use hw::time::{Deadline, Instant, ms};
/// use hw::hal::Clock;
///
/// struct Fixed(Instant);
/// impl Clock for Fixed {
///     fn now(&self) -> Instant { self.0 }
/// }
///
/// let early = Fixed(Instant::ZERO);
/// let mut d = pin!(Deadline::after(&early, ms(1)));
/// assert_eq!(step(d.as_mut()), Poll::Pending);
///
/// let late = Fixed(Instant::ZERO + ms(1));
/// let mut d = pin!(Deadline::at(&late, Instant::ZERO + ms(1)));
/// assert_eq!(step(d.as_mut()), Poll::Ready(()));
/// ```
#[derive(Debug)]
#[must_use = "a Deadline does nothing unless polled"]
pub struct Deadline<'a, C: ?Sized> {
    clock: &'a C,
    at: Instant,
}

impl<'a, C: Clock + ?Sized> Deadline<'a, C> {
    /// Ready once `clock` reads `at` or later.
    #[inline]
    pub const fn at(clock: &'a C, at: Instant) -> Self {
        Self { clock, at }
    }
    /// Ready once `d` has passed on `clock` from now.
    #[inline]
    pub fn after(clock: &'a C, d: Duration) -> Self {
        Self::at(clock, clock.now() + d)
    }
    /// The instant this future waits for.
    #[inline]
    #[must_use]
    pub const fn deadline(&self) -> Instant {
        self.at
    }
}

impl<C: Clock + ?Sized> Future for Deadline<'_, C> {
    type Output = ();
    #[inline]
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        if self.clock.now() >= self.at {
            Poll::Ready(())
        } else {
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use proptest::prelude::*;

    struct Manual(Cell<u64>);
    impl Clock for Manual {
        fn now(&self) -> Instant {
            Instant::from_nanos(self.0.get())
        }
    }

    #[test]
    fn deadline_is_pending_until_the_clock_passes_it() {
        let c = Manual(Cell::new(100));
        let mut d = core::pin::pin!(Deadline::after(&c, ns(50)));
        assert_eq!(d.deadline(), Instant::from_nanos(150));
        assert_eq!(crate::exec::step(d.as_mut()), Poll::Pending);
        c.0.set(149);
        assert_eq!(crate::exec::step(d.as_mut()), Poll::Pending);
        c.0.set(150);
        assert_eq!(crate::exec::step(d.as_mut()), Poll::Ready(()));
    }

    #[test]
    fn constructors_are_the_std_ones() {
        assert_eq!(s(2), Duration::from_secs(2));
        assert_eq!(ms(3), Duration::from_millis(3));
        assert_eq!(us(4), Duration::from_micros(4));
        assert_eq!(ns(5), Duration::from_nanos(5));
    }

    proptest! {
        #[test]
        fn add_saturates_and_since_inverts(a: u64, d: u64) {
            let t = Instant::from_nanos(a);
            let u = t + Duration::from_nanos(d);
            prop_assert_eq!(u.as_nanos(), a.saturating_add(d));
            prop_assert_eq!(u.since(t).as_nanos() as u64, a.saturating_add(d) - a);
            prop_assert_eq!(t.since(u), Duration::ZERO.max(t - u));
            prop_assert!(t.since(u) == Duration::ZERO || d == 0);
        }

        #[test]
        fn huge_durations_saturate(a: u64, secs in (u64::MAX / 1_000_000_000)..u64::MAX) {
            let t = Instant::from_nanos(a) + Duration::from_secs(secs);
            prop_assert_eq!(t.as_nanos(), u64::MAX);
        }
    }
}
