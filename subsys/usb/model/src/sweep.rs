//! Surprise-removal sweeps for class drivers over [`ModelHost`]: run a
//! path once to count its host operations, then once per removal point
//! with [`ModelHost::vanish_after`], and collect every run that did not
//! end in an error whose kind is Gone (a panic, a hang, `Ok`, another
//! kind).
//!
//! ```ignore
//! let failures = usb_model::sweep::sweep(|k| {
//!     let w = world();
//!     if let Some(k) = k { w.model.vanish_after(k) }
//!     (my_path(&w), w.model.ops())
//! });
//! assert!(failures.is_empty(), "{failures:#?}");
//! ```
//!
//! [`ModelHost`]: crate::ModelHost
//! [`ModelHost::vanish_after`]: crate::ModelHost::vanish_after

use std::fmt;
use std::future::Future;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::pin::pin;
use std::task::{Context, Poll};
use std::time::Duration;

use hw::error::Kind;
use sim::{Device, Sim};

/// Longer than any chain of Linux bounds a class driver's path waits on:
/// a run still pending after this much virtual time is hung.
pub const HANG: Duration = Duration::from_secs(600);

/// How one run of a path ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum End {
    /// Every step succeeded.
    Ok,
    /// Step `.0` failed with an error of kind `.1` (`.2` is its `Debug`).
    Err(&'static str, Kind, String),
    /// Step `.0` was still pending after [`HANG`].
    Hung(&'static str),
}

impl End {
    /// A failed step, from any error with a [`Kind`].
    pub fn err(step: &'static str, kind: Kind, e: &impl fmt::Debug) -> Self {
        Self::Err(step, kind, format!("{e:?}"))
    }
}

/// Drive `fut` under `sim`; `None` once virtual time passes [`HANG`]
/// after `start`.
pub fn run_bounded<D: Device, F: Future>(
    sim: &Sim<D>,
    start: hw::Instant,
    fut: F,
) -> Option<F::Output> {
    let mut fut = pin!(fut);
    sim.run(std::future::poll_fn(|cx: &mut Context<'_>| {
        if sim.now() - start > HANG {
            return Poll::Ready(None);
        }
        match fut.as_mut().poll(cx) {
            Poll::Ready(v) => Poll::Ready(Some(v)),
            Poll::Pending => Poll::Pending,
        }
    }))
}

/// Run `path(None)` (no removal; it must end [`End::Ok`] and return the
/// host operations it made), then `path(Some(k))` for every `k` below
/// that count. Returns a line per run that did not end in a Gone error.
///
/// # Panics
///
/// If the clean run does not end `Ok`.
pub fn sweep(path: impl Fn(Option<u64>) -> (End, u64)) -> (u64, Vec<String>) {
    let (clean, total) = path(None);
    assert_eq!(clean, End::Ok, "the path works with the host present");
    let mut bad = Vec::new();
    for k in 0..total {
        match catch_unwind(AssertUnwindSafe(|| path(Some(k)).0)) {
            Ok(End::Err(_, Kind::Gone, _)) => {}
            Ok(other) => bad.push(format!("k={k}: {other:?}")),
            Err(p) => bad.push(format!(
                "k={k}: panic: {}",
                p.downcast_ref::<String>()
                    .cloned()
                    .or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string()))
                    .unwrap_or_default()
            )),
        }
    }
    (total, bad)
}
