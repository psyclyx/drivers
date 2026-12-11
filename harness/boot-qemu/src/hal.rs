//! The [`Hal`] the drivers run against: `hal-baremetal`'s busy-waiting Hal
//! over the generic timer, with driver diagnostics routed to the UART.

use core::fmt;
use core::future::Ready;
use core::time::Duration;

use hal_baremetal::{BusyWaitHal, CoherentDma, VolatileMmio};
use hw::hal::{Barrier, Clock, Diag, Sleep};
use hw::{Fence, Hal, Instant, Level};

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

    /// [`Clock::now`], callable without importing the trait.
    #[inline(always)]
    pub fn now(&self) -> Instant {
        self.inner.now()
    }

    /// [`Sleep::sleep`], callable without importing the trait.
    #[inline]
    pub fn sleep(&self, d: Duration) -> Ready<()> {
        self.inner.sleep(d)
    }
}

impl Clock for QemuHal {
    #[inline(always)]
    fn now(&self) -> Instant {
        QemuHal::now(self)
    }
}

impl Sleep for QemuHal {
    type Delay<'a> = Ready<()>;

    #[inline]
    fn sleep(&self, d: Duration) -> Ready<()> {
        QemuHal::sleep(self, d)
    }
}

impl Barrier for QemuHal {
    #[inline(always)]
    fn fence(&self, f: Fence) {
        self.inner.fence(f);
    }
}

impl Diag for QemuHal {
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
}

impl Hal for QemuHal {
    type Mmio = VolatileMmio;
    type Dma = CoherentDma;
}
