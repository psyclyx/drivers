//! Deterministic suspension of a control callback.
use std::future::pending;

/// One cancellation point in a sequence of provider effects.
///
/// Give [`Interruption::new`] a one-based boundary number. Odd numbers
/// suspend just before the effect, even numbers just after it. Zero
/// disables suspension. A suspended future stays pending on every
/// repoll. Drop that future to cancel it. Later calls using the same
/// helper proceed from the next boundary.
///
/// Poll with [`hw::exec::step`] or bound a driver sequence with
/// [`crate::Sim::run_within`]. There is no timer on the selected
/// boundary. An unguarded [`crate::Sim::run`] would stall.
///
/// ```
/// use hw::exec::step;
/// use sim::Interruption;
/// use std::{pin::pin, task::Poll};
/// let mut cut = Interruption::new(2);
/// let mut enabled = false;
/// let r = step(pin!(cut.around(|| enabled = true)));
/// assert_eq!(r, Poll::Pending);
/// assert!(cut.hit() && enabled);
/// assert_eq!(step(pin!(cut.around(|| enabled = false))), Poll::Ready(()));
/// assert!(!enabled);
/// ```
#[derive(Debug, Default)]
pub struct Interruption {
    at: usize,
    count: usize,
    hit: bool,
}

impl Interruption {
    /// Select a boundary or zero to just count the boundaries.
    #[must_use]
    pub const fn new(at: usize) -> Self {
        Self {
            at,
            count: 0,
            hit: false,
        }
    }
    /// Number of boundaries reached, including a selected interruption.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.count
    }
    /// Whether the selected boundary has been reached.
    #[must_use]
    pub const fn hit(&self) -> bool {
        self.hit
    }

    async fn boundary(&mut self) {
        self.count = self.count.saturating_add(1);
        if self.count == self.at && !self.hit {
            self.hit = true;
            pending::<()>().await;
        }
    }

    /// Run a provider effect between two suspension points. The effect
    /// executes at most once. Both success and failure reach the second
    /// boundary.
    pub async fn around<T>(&mut self, effect: impl FnOnce() -> T) -> T {
        self.boundary().await;
        let output = effect();
        self.boundary().await;
        output
    }
    /// Interrupt immediately before creating the provider future or after
    /// it resolves. An interruption before creation also covers providers
    /// that act synchronously when the future is constructed.
    pub async fn around_async<F: std::future::Future>(
        &mut self,
        effect: impl FnOnce() -> F,
    ) -> F::Output {
        self.boundary().await;
        let output = effect().await;
        self.boundary().await;
        output
    }
}

#[cfg(test)]
mod tests {
    use super::Interruption;
    use crate::{DMA_BASE, FlatRegs, Sim};
    use hw::{exec::step, time::us};
    use std::{pin::pin, task::Poll};

    #[test]
    fn before_and_after_remain_pending_until_dropped() {
        for at in 1..=4 {
            let mut cut = Interruption::new(at);
            let mut effects = 0;
            {
                let mut f = pin!(async {
                    for _ in 0..2 {
                        cut.around(|| effects += 1).await;
                    }
                });
                for _ in 0..3 {
                    assert_eq!(step(f.as_mut()), Poll::Pending);
                }
            }
            assert_eq!(effects, at / 2);
            assert_eq!(cut.count(), at);
            assert!(cut.hit());
            assert_eq!(step(pin!(cut.around(|| false))), Poll::Ready(false));
            assert_eq!(cut.count(), at + 2);
        }
    }

    #[test]
    fn no_interruption_and_a_later_unreached_point() {
        for mut cut in [Interruption::default(), Interruption::new(3)] {
            assert_eq!(step(pin!(cut.around(|| 17))), Poll::Ready(17));
            assert_eq!(cut.count(), 2);
            assert!(!cut.hit());
        }
    }

    #[test]
    fn async_boundaries_bracket_creation_and_completion() {
        for at in 0..=2 {
            let mut cut = Interruption::new(at);
            let mut created = 0;
            let mut polls = 0;
            {
                let mut f = pin!(cut.around_async(|| {
                    created += 1;
                    std::future::poll_fn(|cx| {
                        polls += 1;
                        if polls == 1 {
                            cx.waker().wake_by_ref();
                            Poll::Pending
                        } else {
                            Poll::Ready(Err::<(), _>(6))
                        }
                    })
                }));
                assert_eq!(step(f.as_mut()), Poll::Pending);
                if at == 0 {
                    assert_eq!(step(f.as_mut()), Poll::Ready(Err(6)));
                } else {
                    for _ in 0..3 {
                        assert_eq!(step(f.as_mut()), Poll::Pending);
                    }
                }
            }
            assert_eq!(cut.hit(), at != 0);
            assert_eq!((created, polls), if at == 1 { (0, 0) } else { (1, 2) });
        }
    }

    #[test]
    fn guard_drops_the_selected_call() {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut cut = Interruption::new(2);
        let mut value = 0;
        assert_eq!(s.run_within(us(10), cut.around(|| value += 1)), None);
        assert!(cut.hit());
        assert_eq!(value, 1);
        s.run(cut.around(|| value += 1));
        assert_eq!(value, 2);
    }
}
