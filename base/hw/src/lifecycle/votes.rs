//! Confirmation of independent on/off requests across cancellation.

/// One consumer's requests on up to 64 independent resources.
///
/// Give each resource a distinct ID in `0..64`. Keep the same resource
/// bindings through recovery. The provider arbitrates between consumers,
/// maintains reference counts and imposes hardware delays. The caller
/// chooses the order of requests, including cleanup.
///
/// A cancelled callback may have already changed hardware. Subsequent
/// requests for this ID must establish the desired state idempotently,
/// even when the target matches the last confirmed state.
///
/// ```
/// use hw::{exec::step, lifecycle::Votes};
/// use core::{pin::pin, task::Poll};
/// let mut votes = Votes::new();
/// let mut clock = false;
/// let r = step(pin!(votes.set(3, true, async || {
///     clock = true;
///     core::future::pending::<()>().await;
///     true
/// })));
/// assert_eq!(r, Poll::Pending);
/// assert_eq!(votes.status(3), None);
/// assert!(clock);
/// let r = step(pin!(votes.set(3, false, async || {
///     clock = false;
///     true
/// })));
/// assert_eq!(r, Poll::Ready(true));
/// assert!(!clock && votes.is_clear());
/// ```
#[derive(Debug, Default)]
pub struct Votes {
    held: u64,
    pending: u64,
}

#[derive(Clone, Copy)]
struct Update {
    bit: u64,
    was_pending: bool,
}

impl Votes {
    /// Start with every request withdrawn.
    #[must_use]
    #[inline]
    pub const fn new() -> Self {
        Self {
            held: 0,
            pending: 0,
        }
    }

    /// Last confirmed state. An invalid ID or an interrupted request
    /// has no confirmed state.
    #[must_use]
    #[inline]
    pub const fn status(&self, id: u8) -> Option<bool> {
        if id >= 64 || self.pending & (1 << id) != 0 {
            None
        } else {
            Some(self.held & (1 << id) != 0)
        }
    }

    /// All requests are confirmed withdrawn.
    #[must_use]
    #[inline]
    pub const fn is_clear(&self) -> bool {
        self.held | self.pending == 0
    }

    #[inline]
    fn begin(&mut self, id: u8) -> Option<Update> {
        let bit = 1_u64.checked_shl(u32::from(id))?;
        let was_pending = self.pending & bit != 0;
        self.pending |= bit;
        Some(Update { bit, was_pending })
    }

    #[inline]
    fn finish(&mut self, update: Update, enable: bool, accepted: bool) {
        if accepted {
            if enable {
                self.held |= update.bit;
            } else {
                self.held &= !update.bit;
            }
        }
        if accepted || !update.was_pending {
            self.pending &= !update.bit;
        }
    }

    /// Request `enable`. Return true when confirmed. Skip the callback
    /// for an already confirmed level and reject IDs above 63 without
    /// calling it. The callback returns true after the request settles,
    /// false on refusal without effect. If an earlier attempt may have
    /// taken effect, a refusal leaves that uncertainty intact.
    ///
    /// An interrupted request always invokes the callback again on
    /// [`Self::set`], in whichever direction the caller chooses.
    #[inline]
    pub async fn set(&mut self, id: u8, enable: bool, change: impl AsyncFnOnce() -> bool) -> bool {
        if self.status(id) == Some(enable) {
            return true;
        }
        let Some(update) = self.begin(id) else {
            return false;
        };
        let accepted = change().await;
        self.finish(update, enable, accepted);
        accepted
    }
}

#[cfg(test)]
mod tests {
    use super::Votes;
    use crate::{exec::step, testing::assert_send};
    use core::{future::pending, pin::pin, task::Poll};
    use proptest::prelude::*;

    #[test]
    fn invalid_or_unchanged_ids_never_touch_the_provider() {
        let mut votes = Votes::new();
        for id in [64, 127, u8::MAX] {
            let f = votes.set(id, true, async || panic!());
            assert_send(&f);
            assert_eq!(step(pin!(f)), Poll::Ready(false));
            assert_eq!(votes.status(id), None);
        }
        assert_eq!(
            step(pin!(votes.set(63, false, async || panic!()))),
            Poll::Ready(true)
        );
        assert!(votes.is_clear());
    }

    #[test]
    fn interrupted_release_must_be_reconciled_before_access() {
        let mut votes = Votes::new();
        assert_eq!(
            step(pin!(votes.set(0, true, async || true))),
            Poll::Ready(true)
        );
        assert_eq!(
            step(pin!(votes.set(0, false, async || pending().await))),
            Poll::Pending
        );
        assert_eq!(votes.status(0), None);
        assert_eq!(
            step(pin!(votes.set(0, true, async || false))),
            Poll::Ready(false)
        );
        assert_eq!(votes.status(0), None);
        assert!(!votes.is_clear());
        assert_eq!(
            step(pin!(votes.set(0, true, async || true))),
            Poll::Ready(true)
        );
        assert_eq!(votes.status(0), Some(true));
        assert_eq!(
            step(pin!(votes.set(0, false, async || true))),
            Poll::Ready(true)
        );
        assert!(votes.is_clear());
    }

    proptest! {
        #[test]
        fn tracks_each_resource_once(
            requests in proptest::collection::vec((0_u8..68, any::<bool>(), 0_u8..3), 1..80)
        ) {
            let mut model = [Some(false);64];
            let mut votes = Votes::new();
            for (id,enable,operation) in requests {
                let mut sent = false;
                let actual = step(pin!(votes.set(id,enable,async || {
                    sent = true;
                    if operation == 2 {
                        pending::<()>().await;
                    }
                    operation == 1
                })));
                let Some(state) = model.get_mut(usize::from(id)) else {
                    prop_assert!(!sent);
                    prop_assert_eq!(actual,Poll::Ready(false));
                    continue;
                };
                prop_assert_eq!(sent, *state != Some(enable));
                if !sent || operation == 1 {
                    *state = Some(enable);
                    prop_assert_eq!(actual,Poll::Ready(true));
                } else if operation == 2 {
                    *state = None;
                    prop_assert_eq!(actual,Poll::Pending);
                } else {
                    prop_assert_eq!(actual,Poll::Ready(false));
                }
                prop_assert_eq!(votes.status(id),*state);
                prop_assert_eq!(votes.is_clear(),model == [Some(false);64]);
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn each_vote_changes_only_its_own_bit() {
    let id: u8 = kani::any();
    let mut votes = Votes {
        held: kani::any(),
        pending: kani::any(),
    };
    let old = (votes.held, votes.pending);
    let Some(change) = votes.begin(id) else {
        assert!(id >= 64 && votes.status(id).is_none());
        assert_eq!(old, (votes.held, votes.pending));
        return;
    };
    assert!(id < 64 && votes.status(id).is_none() && !votes.is_clear());
    let bit = 1_u64 << id;
    assert_eq!(votes.held, old.0);
    assert_eq!(votes.pending, old.1 | bit);
    let enable: bool = kani::any();
    let accepted: bool = kani::any();
    votes.finish(change, enable, accepted);
    if accepted {
        assert_eq!(votes.status(id), Some(enable));
        assert_eq!(votes.held & !bit, old.0 & !bit);
        assert_eq!(votes.pending, old.1 & !bit);
    } else {
        assert_eq!(old, (votes.held, votes.pending));
    }
}
