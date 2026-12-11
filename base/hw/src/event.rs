//! Structured events: what a caller can observe of every driver without
//! any driver code.
//!
//! Drivers never construct an [`Event`]. `hw` does, at three choke points
//! every driver already goes through:
//!
//! | Event | Emitted by | Replaces |
//! |-------|------------|----------|
//! | [`Event::Waited`] | the end of every bounded wait ([`wait`](crate::wait)) | per-driver "timed out, CSTS=…" logs |
//! | [`Event::Entered`] | [`lifecycle::enter`](crate::lifecycle::enter) | ad-hoc "controller enabled" logs |
//! | [`Event::Ignored`] | [`ignore`] | silent `let _ = …await` |
//!
//! They reach the caller through [`Diag::event`], gated by
//! [`Diag::events_enabled`]; with the default `Diag` nothing is built and
//! no code is emitted. No event comes from a data path or an IRQ path.
//!
//! The names in an event come from a [`Label`]: a driver's `Wait` and
//! `State` enums implement it (through [`errors!`](crate::errors) and
//! [`staged!`](crate::staged)), so an event says which device and which
//! wait or state by name.

use core::fmt;
use core::time::Duration;

use crate::hal::Diag;
use crate::lifecycle::Stage;
use crate::wait::Bound;

/// A value with a stable name, owned by a device: a wait, a lifecycle
/// state, an error variant.
///
/// [`errors!`](crate::errors) and [`staged!`](crate::staged) implement it;
/// by hand it is
///
/// ```
/// use hw::Label;
///
/// # const DEVICE: &str = "pit";
/// #[derive(Debug, Clone, Copy)]
/// enum Wait { Counting }
/// impl Label for Wait {
///     const DEVICE: &'static str = DEVICE;
///     fn name(&self) -> &'static str {
///         match self { Wait::Counting => "Counting" }
///     }
/// }
/// assert_eq!(Wait::Counting.name(), "Counting");
/// ```
pub trait Label {
    /// The owning device: the defining crate's `DEVICE` constant.
    const DEVICE: &'static str;
    /// The name of this value, typically its variant name without payload.
    fn name(&self) -> &'static str;
}

/// How a bounded wait ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// The condition held.
    Ready,
    /// The bound elapsed. `last` is the last register value a register wait
    /// read (`None` for a wait on a closure).
    TimedOut {
        /// The last value read, widened to 64 bits.
        last: Option<u64>,
    },
    /// A register read all ones: the device has left the bus.
    Gone,
    /// A [`wait::Paced`](crate::wait::Paced) wait ended without the
    /// condition or a timeout: an awaited operation's error returned
    /// early (the caller has the error), or the wait was dropped.
    Failed,
}

/// Something a driver did that a caller may want to see.
///
/// Built only when [`Diag::events_enabled`] is `true`, and only inside
/// `hw`. Borrowed data lives for the call to [`Diag::event`]; a sink that
/// keeps events copies what it needs (every name is `&'static str`).
#[non_exhaustive]
#[derive(Debug, Clone, Copy)]
pub enum Event<'a> {
    /// A bounded wait ended (every wait, whatever the outcome).
    Waited {
        /// The waiting driver's `DEVICE`.
        device: &'static str,
        /// The wait's [`Label`] name (`"NotReady"`).
        what: &'static str,
        /// The bound it ran under.
        bound: Bound,
        /// How long it took, on [`Clock::now`](crate::hal::Clock::now).
        elapsed: Duration,
        /// How it ended.
        outcome: Outcome,
    },
    /// A driver's lifecycle state changed.
    Entered {
        /// The driver's `DEVICE`.
        device: &'static str,
        /// The state it left.
        from: &'static str,
        /// The state it entered.
        to: &'static str,
        /// The shared stage `to` belongs to.
        stage: Stage,
    },
    /// A driver discarded a failed result because Linux does.
    Ignored {
        /// The driver's `DEVICE`.
        device: &'static str,
        /// What failed (a [`Label`] name).
        what: &'static str,
        /// The error, formatted on demand.
        error: fmt::Arguments<'a>,
    },
}

impl Event<'_> {
    /// The device the event is about.
    #[must_use]
    pub const fn device(&self) -> &'static str {
        match self {
            Event::Waited { device, .. }
            | Event::Entered { device, .. }
            | Event::Ignored { device, .. } => device,
        }
    }
}

impl fmt::Display for Event<'_> {
    /// One line, device first:
    /// `nvme: wait NotReady timed out after 5ms (bound 5ms, poll 100µs, last 0x1)`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Event::Waited {
                device,
                what,
                bound,
                elapsed,
                outcome,
            } => {
                write!(f, "{device}: wait {what} ")?;
                match outcome {
                    Outcome::Ready => write!(f, "ready after {elapsed:?}")?,
                    Outcome::TimedOut { .. } => write!(f, "timed out after {elapsed:?}")?,
                    Outcome::Gone => write!(f, "found the device gone after {elapsed:?}")?,
                    Outcome::Failed => write!(f, "failed after {elapsed:?}")?,
                }
                write!(f, " (bound {:?}, poll {:?}", bound.limit, bound.poll)?;
                if let Outcome::TimedOut { last: Some(v) } = outcome {
                    write!(f, ", last {v:#x}")?;
                }
                f.write_str(")")
            }
            Event::Entered {
                device,
                from,
                to,
                stage,
            } => write!(f, "{device}: {from} -> {to} ({stage:?})"),
            Event::Ignored {
                device,
                what,
                error,
            } => write!(f, "{device}: ignored {what}: {error}"),
        }
    }
}

/// Discard `result` where Linux ignores a return value, saying so.
///
/// Replaces `let _ = …await;`: the result is still dropped, but a failure
/// becomes an [`Event::Ignored`] naming `what`, so a caller can see what a
/// driver chose not to act on. Keep the `// linux:` citation beside it.
///
/// ```
/// use hw::{Label, NopHal, ArrayMmio, dma::HostDma};
///
/// # const DEVICE: &str = "e1000e";
/// #[derive(Debug, Clone, Copy)]
/// enum Step { PhyReset }
/// impl Label for Step {
///     const DEVICE: &'static str = DEVICE;
///     fn name(&self) -> &'static str { "PhyReset" }
/// }
///
/// let hal = NopHal::<ArrayMmio<4>, HostDma<[u8; 0]>>::new();
/// let r: Result<(), &str> = Err("semaphore busy");
/// // linux: e1000_phy_hw_reset() result ignored in e1000e_reset()
/// hw::ignore(&hal, Step::PhyReset, r);
/// ```
#[inline]
#[allow(clippy::needless_pass_by_value)] // `ignore(hal, Wait::X, r)` reads better than `&Wait::X`
pub fn ignore<H, W, T, E>(hal: &H, what: W, result: Result<T, E>)
where
    H: Diag + ?Sized,
    W: Label,
    E: fmt::Display,
{
    if let Err(e) = result
        && hal.events_enabled()
    {
        hal.event(&Event::Ignored {
            device: W::DEVICE,
            what: what.name(),
            error: format_args!("{e}"),
        });
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use core::cell::RefCell;
    use std::string::{String, ToString};
    use std::vec::Vec;

    /// A `Diag` that keeps every event as its `Display` line.
    #[derive(Default)]
    pub(crate) struct Events(pub(crate) RefCell<Vec<String>>);
    impl Diag for Events {
        fn events_enabled(&self) -> bool {
            true
        }
        fn event(&self, e: &Event<'_>) {
            self.0.borrow_mut().push(e.to_string());
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(crate) enum W {
        Ready,
    }
    impl Label for W {
        const DEVICE: &'static str = "test";
        fn name(&self) -> &'static str {
            "Ready"
        }
    }

    #[test]
    fn ignore_reports_only_failures_and_only_when_asked() {
        struct Deaf;
        impl Diag for Deaf {
            fn event(&self, _: &Event<'_>) {
                panic!("built an event nobody enabled");
            }
        }
        let ev = Events::default();
        ignore(&ev, W::Ready, Ok::<_, &str>(()));
        ignore(&ev, W::Ready, Err::<(), _>("busy"));
        assert_eq!(*ev.0.borrow(), ["test: ignored Ready: busy"]);
        ignore(&Deaf, W::Ready, Err::<(), _>("busy"));
    }

    #[test]
    fn waited_lines() {
        let e = Event::Waited {
            device: "nvme",
            what: "NotReady",
            bound: Bound::new(Duration::from_millis(5), Duration::from_micros(100)),
            elapsed: Duration::from_millis(5),
            outcome: Outcome::TimedOut { last: Some(1) },
        };
        assert_eq!(
            e.to_string(),
            "nvme: wait NotReady timed out after 5ms (bound 5ms, poll 100µs, last 0x1)"
        );
        assert_eq!(e.device(), "nvme");
        let e = Event::Entered {
            device: "nvme",
            from: "Disabled",
            to: "Ready",
            stage: Stage::Running,
        };
        assert_eq!(e.to_string(), "nvme: Disabled -> Ready (Running)");
    }
}
