//! The [`Hal`] the drivers run against: `hal-baremetal`'s busy-waiting Hal
//! over the generic timer, with driver diagnostics routed to the UART.

use core::fmt;
use core::future::Future;
use core::time::Duration;

use hal_baremetal::{BusyWaitHal, CoherentDma, VolatileMmio};
use pure_hw::{Fence, Hal, Instant, Level};

use crate::{clock, println};

/// Lowest level of driver log message echoed to the console.
const LOG_LEVEL: Level = Level::Debug;

/// Busy-wait [`Hal`] on `CNTPCT_EL0`, logging to the console.
///
/// Time, sleeping and fences delegate to [`BusyWaitHal`]; this type only
/// adds a log sink, which the reference Hal deliberately leaves out.
pub struct QemuHal {
    inner: BusyWaitHal<fn() -> u64>,
}

impl QemuHal {
    /// A Hal reading the generic timer.
    pub const fn new() -> Self {
        Self {
            inner: BusyWaitHal::new(clock::now_ns),
        }
    }
}

impl Hal for QemuHal {
    type Mmio = VolatileMmio;
    type Dma = CoherentDma;

    #[inline(always)]
    fn now(&self) -> Instant {
        self.inner.now()
    }

    #[inline]
    fn sleep(&self, d: Duration) -> impl Future<Output = ()> + '_ {
        self.inner.sleep(d)
    }

    #[inline(always)]
    fn fence(&self, f: Fence) {
        self.inner.fence(f);
    }

    fn log(&self, level: Level, args: fmt::Arguments<'_>) {
        let tag = match level {
            Level::Error => "E",
            Level::Warn => "W",
            Level::Info => "I",
            Level::Debug => "D",
        };
        println!("  [{tag}] {args}");
    }

    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        level <= LOG_LEVEL
    }
}
