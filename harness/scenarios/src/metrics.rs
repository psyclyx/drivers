//! What the drivers' bounded waits did over a whole QEMU run, from `hw`'s
//! structured events: [`Logged`](crate::hal::Logged) turns events on and
//! feeds each into one [`probe::metrics::Counters`]; the runner prints
//! [`summary`] once, after the last scenario. One line per device: how many
//! waits it ran, how many timed out, found it gone or failed, and its
//! slowest wait against that wait's bound. Observation only: nothing here
//! changes a scenario's outcome.
//!
//! Register traffic per operation would need every scenario's register
//! block wrapped in `probe::Traced`; the per-driver `tests/audit.rs` runs
//! do that under `sim`.

use core::cell::RefCell;
use core::time::Duration;

use hw::event::Event;
use probe::Record;
use probe::metrics::Counters;

use crate::println;

/// Distinct `(device, wait label)` pairs kept; more are counted in
/// `waits_untracked` and reported.
const LABELS: usize = 160;

/// The run's counters, created on the first event.
pub struct Metrics(RefCell<Option<Counters<LABELS>>>);

// SAFETY: the harness runs on one CPU, and scenarios (the concurrent one
// included) run on that one context; interrupt handlers do not reach
// `Diag::event`. `record` uses `try_borrow_mut`, so a re-entrant call would
// drop its record rather than alias the counters.
unsafe impl Sync for Metrics {}

/// The one instance [`Logged`](crate::hal::Logged) records into.
pub static METRICS: Metrics = Metrics(RefCell::new(None));

impl Metrics {
    /// Count `event` (waits, lifecycle transitions, ignored failures).
    pub fn record(&self, event: &Event<'_>) {
        let Some(r) = Record::from_event(event) else {
            return;
        };
        if let Ok(mut c) = self.0.try_borrow_mut() {
            c.get_or_insert_with(Counters::default).add(&r);
        }
    }
}

/// Per device, folded from the per-label table at print time.
#[derive(Clone, Copy)]
struct Device {
    name: &'static str,
    waits: u64,
    timeouts: u64,
    gone: u64,
    failed: u64,
    slowest: &'static str,
    max: Duration,
    limit: Duration,
}

/// Print one line per device that waited, in order of first wait, then
/// the run's lifecycle transitions and ignored failures.
pub fn summary() {
    let Ok(c) = METRICS.0.try_borrow() else {
        return;
    };
    let Some(c) = c.as_ref() else {
        println!("metrics: no driver waits recorded");
        return;
    };
    let mut devs: [Option<Device>; 48] = [None; 48];
    let mut extra = 0u32;
    for w in c.waits() {
        let slot = devs
            .iter_mut()
            .find(|d| d.is_none_or(|d| d.name == w.device));
        let Some(slot) = slot else {
            extra += 1;
            continue;
        };
        let d = slot.get_or_insert(Device {
            name: w.device,
            waits: 0,
            timeouts: 0,
            gone: 0,
            failed: 0,
            slowest: w.what,
            max: Duration::ZERO,
            limit: w.limit,
        });
        d.waits += w.count;
        d.timeouts += w.timeouts;
        d.gone += w.gone;
        d.failed += w.failed;
        if w.max >= d.max {
            (d.slowest, d.max, d.limit) = (w.what, w.max, w.limit);
        }
    }
    println!("metrics (driver waits over the whole run):");
    for d in devs.iter().flatten() {
        let pct = (d.max.as_nanos() * 100)
            .checked_div(d.limit.as_nanos())
            .unwrap_or(0);
        println!(
            "  {:<12} {:>6} waits, {} timed out, {} gone, {} failed; slowest {} {:?} ({}% of {:?})",
            d.name, d.waits, d.timeouts, d.gone, d.failed, d.slowest, d.max, pct, d.limit
        );
    }
    println!(
        "  lifecycle transitions {}, ignored failures {}",
        c.transitions, c.ignored
    );
    if c.waits_untracked > 0 || extra > 0 {
        println!(
            "  not shown: {} waits past the label table, {extra} labels past the device table",
            c.waits_untracked
        );
    }
}
