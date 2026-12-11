//! Running control-path futures without an executor.
//!
//! A driver's control path is an `async fn`; its future is a plain value
//! the caller may poll however it likes. An embedder with an executor
//! spawns it. One without polls it here: [`step`] polls once with a
//! no-op waker, and [`Task`] keeps a pinned future and its output so a
//! boot loop can advance several bring-ups in turn, interleaved with any
//! other work, with no executor, no allocation and no threads.
//!
//! Pair it with a [`Sleep`](crate::hal::Sleep) whose `Delay` is
//! [`time::Deadline`](crate::time::Deadline), so a sleeping driver returns
//! `Pending` instead of blocking the loop:
//!
//! ```
//! use core::pin::pin;
//! use hw::exec::Task;
//!
//! async fn bring_up(n: u32) -> u32 { n * 2 }
//!
//! let a = pin!(bring_up(1));
//! let b = pin!(bring_up(2));
//! let (mut a, mut b) = (Task::new(a), Task::new(b));
//! loop {
//!     // `&` not `&&`: every task is polled on every pass.
//!     let done = a.poll() & b.poll();
//!     // ... other boot work ...
//!     if done { break; }
//! }
//! assert_eq!((a.take(), b.take()), (Some(2), Some(4)));
//! ```

use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll, Waker};

/// Poll `fut` once with a no-op waker.
///
/// The caller decides when to poll again: on its next loop iteration,
/// after an interrupt, or when a [`Deadline`](crate::time::Deadline) it
/// knows about has passed.
#[inline]
pub fn step<F: Future + ?Sized>(fut: Pin<&mut F>) -> Poll<F::Output> {
    fut.poll(&mut Context::from_waker(Waker::noop()))
}

/// A pinned future and, once it finishes, its output.
///
/// The future is pinned by the caller (`core::pin::pin!` on the stack, or
/// a static), so `Task` needs neither allocation nor `unsafe`. A finished
/// future is never polled again.
#[derive(Debug)]
pub struct Task<'a, F: Future + ?Sized> {
    fut: Pin<&'a mut F>,
    state: State<F::Output>,
}

#[derive(Debug)]
enum State<T> {
    Running,
    Done(T),
    Taken,
}

impl<'a, F: Future + ?Sized> Task<'a, F> {
    /// Track `fut`, which has not finished yet.
    #[inline]
    pub const fn new(fut: Pin<&'a mut F>) -> Self {
        Self {
            fut,
            state: State::Running,
        }
    }

    /// Poll the future once if it is still running. Returns whether it has
    /// finished (now or earlier).
    #[inline]
    pub fn poll(&mut self) -> bool {
        if let State::Running = self.state
            && let Poll::Ready(v) = step(self.fut.as_mut())
        {
            self.state = State::Done(v);
        }
        !matches!(self.state, State::Running)
    }

    /// Has the future finished?
    #[inline]
    #[must_use]
    pub const fn is_done(&self) -> bool {
        !matches!(self.state, State::Running)
    }

    /// The output, once: `None` while running and after it was taken.
    #[inline]
    pub fn take(&mut self) -> Option<F::Output> {
        match core::mem::replace(&mut self.state, State::Taken) {
            State::Done(v) => Some(v),
            State::Running => {
                self.state = State::Running;
                None
            }
            State::Taken => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use core::pin::pin;

    /// Pending `n` times, then ready with `n`.
    struct Countdown<'a>(&'a Cell<u32>, u32);
    impl Future for Countdown<'_> {
        type Output = u32;
        fn poll(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<u32> {
            self.0.set(self.0.get() + 1);
            if self.0.get() > self.1 {
                Poll::Ready(self.1)
            } else {
                Poll::Pending
            }
        }
    }

    #[test]
    fn tasks_interleave_and_finished_ones_are_not_repolled() {
        let (pa, pb) = (Cell::new(0), Cell::new(0));
        let fa = pin!(Countdown(&pa, 1));
        let fb = pin!(Countdown(&pb, 3));
        let (mut a, mut b) = (Task::new(fa), Task::new(fb));
        let mut passes = 0;
        while !(a.poll() & b.poll()) {
            passes += 1;
        }
        assert_eq!(passes, 3);
        // `a` finished on the second pass and was polled exactly twice.
        assert_eq!(pa.get(), 2);
        assert_eq!(pb.get(), 4);
        assert!(a.is_done() && b.is_done());
        assert_eq!(a.take(), Some(1));
        assert_eq!(b.take(), Some(3));
        assert_eq!(b.take(), None);
    }

    #[test]
    fn step_polls_once() {
        let p = Cell::new(0);
        let mut f = pin!(Countdown(&p, 1));
        assert_eq!(step(f.as_mut()), Poll::Pending);
        assert_eq!(step(f.as_mut()), Poll::Ready(1));
        assert_eq!(p.get(), 2);
    }
}
