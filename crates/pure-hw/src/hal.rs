//! The caller's environment: time, waiting, memory ordering, diagnostics.
//!
//! [`Hal`] bundles the handful of effects a driver needs that are not tied to
//! a particular register region or buffer. A driver is generic over one
//! `H: Hal`, and names the caller's register and buffer types through
//! `H::Mmio` and `H::Dma`.

use core::fmt;
use core::future::Future;
use core::time::Duration;

use crate::dma::DmaBuffer;
use crate::mmio::Mmio;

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
    /// `self + d`, saturating.
    #[inline(always)]
    #[must_use]
    pub fn saturating_add(self, d: Duration) -> Self {
        let ns = u64::try_from(d.as_nanos()).unwrap_or(u64::MAX);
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

/// A memory ordering barrier the driver needs between its own accesses.
///
/// Drivers request the weakest barrier that is correct; the caller maps it
/// to whatever its architecture provides (and may ignore it on wasm or in a
/// simulator).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fence {
    /// Order prior writes to device-shared memory before a following MMIO
    /// write (Linux `dma_wmb`/`wmb`). Issued before ringing a doorbell.
    DmaWrite,
    /// Order a prior read of device-shared memory before following reads
    /// (Linux `dma_rmb`/`rmb`). Issued after observing a completion flag
    /// and before reading the rest of the entry.
    DmaRead,
    /// Full barrier (Linux `mb`).
    Full,
}

/// Severity of a diagnostic message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// Something the device did that the driver cannot recover from.
    Error,
    /// Recoverable or suspicious; the driver carried on.
    Warn,
    /// Normal lifecycle events (probe, reset, link up).
    Info,
    /// Noisy detail for debugging.
    Debug,
}

/// The caller's environment.
///
/// All methods take `&self`; a caller that needs state behind them uses
/// interior mutability or a handle to its own context.
pub trait Hal {
    /// The caller's register region type.
    type Mmio: Mmio;
    /// The caller's device-shared memory type.
    type Dma: DmaBuffer;

    /// The current time on a monotonic clock.
    fn now(&self) -> Instant;

    /// Yield to the caller for roughly `d`.
    ///
    /// This is the only place a control-path future returns `Pending`. A
    /// caller may block inside it and return a ready future, may register a
    /// timer with its executor, or in a simulator may advance virtual time.
    /// Drivers never rely on the exact duration: they re-check the clock.
    fn sleep(&self, d: Duration) -> impl Future<Output = ()> + '_;

    /// Issue a memory barrier.
    fn fence(&self, fence: Fence);

    /// Emit a diagnostic. The default discards it.
    ///
    /// Use the [`log!`](crate::log) macro rather than calling this directly
    /// so that argument formatting is skipped when the caller discards logs.
    #[inline(always)]
    fn log(&self, level: Level, args: fmt::Arguments<'_>) {
        let _ = (level, args);
    }

    /// Does the caller want messages at `level`? Lets drivers skip building
    /// expensive arguments. Default: everything but `Debug`.
    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        level < Level::Debug
    }
}

impl<H: Hal + ?Sized> Hal for &H {
    type Mmio = H::Mmio;
    type Dma = H::Dma;
    #[inline(always)]
    fn now(&self) -> Instant {
        (**self).now()
    }
    #[inline(always)]
    fn sleep(&self, d: Duration) -> impl Future<Output = ()> + '_ {
        (**self).sleep(d)
    }
    #[inline(always)]
    fn fence(&self, fence: Fence) {
        (**self).fence(fence);
    }
    #[inline(always)]
    fn log(&self, level: Level, args: fmt::Arguments<'_>) {
        (**self).log(level, args);
    }
    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        (**self).log_enabled(level)
    }
}

/// A [`Hal`] with nothing behind it: the clock is stuck at zero, sleeping
/// resolves immediately, fences and logs do nothing.
///
/// For benchmarks, unit tests and proof harnesses that want a driver's own
/// cost and nothing else; pair it with [`ArrayMmio`](crate::ArrayMmio) and
/// [`HostDma`](crate::dma::HostDma). `M` and `D` are the register and
/// buffer types the driver will be instantiated with.
pub struct NopHal<M, D>(core::marker::PhantomData<fn() -> (M, D)>);

impl<M, D> NopHal<M, D> {
    /// The no-op environment.
    #[must_use]
    pub const fn new() -> Self {
        Self(core::marker::PhantomData)
    }
}

impl<M, D> Default for NopHal<M, D> {
    fn default() -> Self {
        Self::new()
    }
}

impl<M, D> Clone for NopHal<M, D> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<M, D> Copy for NopHal<M, D> {}

impl<M, D> fmt::Debug for NopHal<M, D> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("NopHal")
    }
}

impl<M: Mmio, D: DmaBuffer> Hal for NopHal<M, D> {
    type Mmio = M;
    type Dma = D;
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::ZERO
    }
    #[inline(always)]
    fn sleep(&self, _: Duration) -> impl Future<Output = ()> + '_ {
        core::future::ready(())
    }
    #[inline(always)]
    fn fence(&self, _: Fence) {}
    #[inline(always)]
    fn log(&self, _: Level, _: fmt::Arguments<'_>) {}
    #[inline(always)]
    fn log_enabled(&self, _: Level) -> bool {
        false
    }
}

/// Log through a [`Hal`], formatting arguments only if the level is enabled.
///
/// ```ignore
/// log!(hal, Warn, "controller reported CFS, resetting (csts={csts:#x})");
/// ```
#[macro_export]
macro_rules! log {
    ($hal:expr, $level:ident, $($arg:tt)*) => {{
        let hal = &$hal;
        let level = $crate::hal::Level::$level;
        if $crate::hal::Hal::log_enabled(hal, level) {
            $crate::hal::Hal::log(hal, level, format_args!($($arg)*));
        }
    }};
}

/// Drive a control-path future to completion by polling it in a loop.
///
/// Suitable for callers whose [`Hal::sleep`] blocks (and so always returns a
/// ready future) or whose sleep is a no-op because the caller busy-waits.
/// Callers with a real executor should spawn the future there instead.
///
/// Uses a no-op waker; the future is polled again immediately whenever it
/// returns `Pending`, so a sleep that returns `Pending` without blocking will
/// spin. `on_pending` is called on every `Pending` so the caller can yield.
pub fn block_on<F: Future>(fut: F, mut on_pending: impl FnMut()) -> F::Output {
    use core::pin::pin;
    use core::task::{Context, Poll, Waker};
    let mut fut = pin!(fut);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(v) => return v,
            Poll::Pending => on_pending(),
        }
    }
}
