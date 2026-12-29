//! The [`Hal`](halos::pure::drivers::hw::Hal)s the drivers run against: `hal-baremetal`'s
//! [`BusyWaitHal`] (every scenario) and [`PollingHal`] (concurrent
//! bring-up) over the machine's nanosecond clock, with driver diagnostics
//! routed to the console and driver events to [`crate::metrics`].

use core::fmt;
use core::time::Duration;

use hal_baremetal::{BusyWaitHal, PollingHal};
use halos::pure::drivers::hw::event::Event;
use halos::pure::drivers::hw::hal::{Barrier, Clock, Diag, Sleep};
use halos::pure::drivers::hw::{Fence, Instant, Level};

use crate::clock;
use crate::println;

/// Lowest level of driver log message echoed to the console.
const LOG_LEVEL: Level = Level::Debug;

/// A `hal-baremetal` Hal plus a log sink, which the reference Hals
/// deliberately leave out. Time, sleeping and fences delegate to `H`.
#[derive(Debug)]
pub struct Logged<H>(H);

/// Busy-wait Hal on the machine clock: `sleep` spins and is `Ready`, so
/// `block_on` blocks. What every scenario but the concurrent one uses.
pub type QemuHal = Logged<BusyWaitHal<fn() -> u64>>;

/// Polling Hal on the machine clock: `sleep` returns a
/// [`Deadline`](halos::pure::drivers::hw::time::Deadline) that is `Pending` until it passes, so a
/// sleeping driver yields to the loop polling it.
pub type PollingQemuHal = Logged<PollingHal<fn() -> u64>>;

impl QemuHal {
    /// A busy-waiting Hal reading the machine clock.
    pub const fn new() -> Self {
        Logged(BusyWaitHal::new(clock::now_ns))
    }
}

impl Default for QemuHal {
    fn default() -> Self {
        Self::new()
    }
}

impl PollingQemuHal {
    /// A polling Hal reading the machine clock.
    pub const fn polling() -> Self {
        Logged(PollingHal::new(clock::now_ns))
    }
}

impl<H: Sleep> Logged<H> {
    /// [`Clock::now`], callable without importing the trait.
    #[inline(always)]
    pub fn now(&self) -> Instant {
        self.0.now()
    }

    /// [`Sleep::sleep`], callable without importing the trait.
    #[inline]
    pub fn sleep(&self, d: Duration) -> H::Delay<'_> {
        self.0.sleep(d)
    }
}

impl<H: Clock> Clock for Logged<H> {
    #[inline(always)]
    fn now(&self) -> Instant {
        self.0.now()
    }
}

impl<H: Sleep> Sleep for Logged<H> {
    type Delay<'a>
        = H::Delay<'a>
    where
        Self: 'a;

    #[inline]
    fn sleep(&self, d: Duration) -> H::Delay<'_> {
        self.0.sleep(d)
    }
}

impl<H: Barrier> Barrier for Logged<H> {
    #[inline(always)]
    fn fence(&self, f: Fence) {
        self.0.fence(f);
    }
}

impl<H> Diag for Logged<H> {
    /// `  [I nvme] message`: the level, then the emitting crate's `DEVICE`.
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {
        let tag = match level {
            Level::Error => "E",
            Level::Warn => "W",
            Level::Info => "I",
            Level::Debug => "D",
        };
        println!("  [{tag} {device}] {args}");
    }

    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        level <= LOG_LEVEL
    }

    /// On: every bounded wait, lifecycle transition and ignored failure is
    /// counted for the end-of-run summary ([`crate::metrics`]).
    #[inline(always)]
    fn events_enabled(&self) -> bool {
        true
    }

    #[inline]
    fn event(&self, event: &Event<'_>) {
        crate::metrics::METRICS.record(event);
    }
}
