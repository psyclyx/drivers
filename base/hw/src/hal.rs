//! The caller's environment, split by capability: time ([`Clock`]),
//! waiting ([`Sleep`]), memory ordering ([`Barrier`]) and diagnostics
//! ([`Diag`]).
//!
//! A driver asks for the narrowest set it uses:
//!
//! | Context | Bound | Why |
//! |---------|-------|-----|
//! | data path (submit, complete) | `B: Barrier` | it fences, never waits or logs |
//! | control path (reset, bring-up) | `H: Sleep + Diag` (plus `Barrier` if it publishes memory) | it waits and reports |
//! | IRQ entry (`take_irq`) | nothing | it touches registers only, so it cannot log |
//!
//! [`Hal`] is the four together. During cohesion pass 4 it also still
//! names the caller's register and buffer types (`H::Mmio`, `H::Dma`) so
//! drivers written against it keep compiling; new code is generic over
//! `M: Mmio` and `D: DmaBuffer` directly and does not use them.
//!
//! An embedder implements the four small traits once; every driver then
//! runs against it. `hw` ships the two common [`Sleep::Delay`] types:
//! [`core::future::Ready`] for a sleep that blocks, and
//! [`time::Deadline`](crate::time::Deadline) for an embedder that polls its
//! futures itself.

use core::fmt;
use core::future::Future;
use core::time::Duration;

use crate::dma::DmaBuffer;
use crate::event::Event;
use crate::mmio::Mmio;
pub use crate::time::Instant;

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

/// A monotonic clock.
pub trait Clock {
    /// The current time. Never goes backwards.
    fn now(&self) -> Instant;
}

/// Yielding for a while: the only source of `Pending` in a control path.
///
/// `Delay` is a named type (not `impl Future`) so a generic embedder can
/// require it to be `Send` (`for<'a> H::Delay<'a>: Send`) and so a driver
/// future's `Send`-ness follows from its parameters.
///
/// **A sleep may complete early** (on an interrupt, spuriously, or at
/// once): every driver wait re-checks its condition and measures its bound
/// on [`Clock::now`], never by counting sleeps. A bound's poll interval is
/// therefore an upper bound on latency, not a schedule, and an embedder
/// that wakes a device's sleeping futures from its interrupt handler gets
/// interrupt-driven waits for free.
///
/// Ready-made delays: [`core::future::Ready<()>`] when the sleep blocks
/// inside `sleep` (a boot-time busy wait), [`Deadline`](crate::time::Deadline)
/// when the embedder polls futures itself, or the executor's own timer.
///
/// ```
/// use core::future::{Ready, ready};
/// use core::time::Duration;
/// use hw::hal::{Clock, Sleep};
/// use hw::Instant;
///
/// /// A clock that jumps forward by whatever it is asked to sleep.
/// struct Virtual(core::cell::Cell<u64>);
/// impl Clock for Virtual {
///     fn now(&self) -> Instant { Instant::from_nanos(self.0.get()) }
/// }
/// impl Sleep for Virtual {
///     type Delay<'a> = Ready<()>;
///     fn sleep(&self, d: Duration) -> Ready<()> {
///         self.0.set(self.0.get() + d.as_nanos() as u64);
///         ready(())
///     }
/// }
/// ```
pub trait Sleep: Clock {
    /// The future [`sleep`](Self::sleep) returns.
    type Delay<'a>: Future<Output = ()> + 'a
    where
        Self: 'a;

    /// Yield to the caller for roughly `d` (possibly less; see above).
    ///
    /// A caller may block inside it and return a ready future, may register
    /// a timer with its executor, or in a simulator may advance virtual
    /// time.
    fn sleep(&self, d: Duration) -> Self::Delay<'_>;
}

/// Memory barriers.
pub trait Barrier {
    /// Issue `fence`.
    fn fence(&self, fence: Fence);
}

/// Diagnostics: log lines and structured events.
///
/// Every method has a default that discards, and the `*_enabled` gates let
/// a driver skip building what nobody reads: with the defaults, no
/// formatting and no event construction is compiled in at all.
///
/// * Log lines come through the [`log!`](crate::log) macro, which passes
///   the calling crate's `DEVICE` name, so a sink can prefix or filter by
///   device and drivers never type their own prefix.
/// * [`Event`]s come from `hw` itself: every bounded wait
///   ([`wait`](crate::wait)), every lifecycle transition
///   ([`lifecycle::enter`](crate::lifecycle::enter)) and every result a
///   driver deliberately discards ([`ignore`](crate::event::ignore)).
///   Implementing [`event`](Self::event) and returning `true` from
///   [`events_enabled`](Self::events_enabled) gives a tracer, a metrics
///   counter or an audit log over every driver with no driver code.
pub trait Diag {
    /// Emit a diagnostic from `device`. The default discards it.
    ///
    /// Use the [`log!`](crate::log) macro rather than calling this directly
    /// so that argument formatting is skipped when the caller discards logs.
    #[inline(always)]
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {
        let _ = (level, device, args);
    }

    /// Does the caller want messages at `level`? Lets drivers skip building
    /// expensive arguments. Default: everything but `Debug`.
    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        level < Level::Debug
    }

    /// Does the caller want [`Event`]s? `hw` builds an event (and reads the
    /// clock for its elapsed time) only when this is `true`. Default
    /// `false`: implement it together with [`event`](Self::event).
    #[inline(always)]
    fn events_enabled(&self) -> bool {
        false
    }

    /// Observe a structured event. The default discards it.
    #[inline(always)]
    fn event(&self, event: &Event<'_>) {
        let _ = event;
    }
}

/// The whole environment: [`Sleep`] (and so [`Clock`]), [`Barrier`] and
/// [`Diag`].
///
/// The associated types name the caller's register and buffer types for
/// drivers that still spell them `H::Mmio`/`H::Dma`. They go away at the
/// end of cohesion pass 4, when `Hal` becomes a blanket alias for the
/// three supertraits; new code takes `M: Mmio`/`D: DmaBuffer` parameters
/// and the narrowest of the supertraits it needs.
pub trait Hal: Sleep + Barrier + Diag {
    /// The caller's register region type.
    type Mmio: Mmio;
    /// The caller's device-shared memory type.
    type Dma: DmaBuffer;
}

impl<C: Clock + ?Sized> Clock for &C {
    #[inline(always)]
    fn now(&self) -> Instant {
        (**self).now()
    }
}

impl<S: Sleep + ?Sized> Sleep for &S {
    type Delay<'a>
        = S::Delay<'a>
    where
        Self: 'a;
    #[inline(always)]
    fn sleep(&self, d: Duration) -> Self::Delay<'_> {
        (**self).sleep(d)
    }
}

impl<B: Barrier + ?Sized> Barrier for &B {
    #[inline(always)]
    fn fence(&self, fence: Fence) {
        (**self).fence(fence);
    }
}

impl<D: Diag + ?Sized> Diag for &D {
    #[inline(always)]
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {
        (**self).log(level, device, args);
    }
    #[inline(always)]
    fn log_enabled(&self, level: Level) -> bool {
        (**self).log_enabled(level)
    }
    #[inline(always)]
    fn events_enabled(&self) -> bool {
        (**self).events_enabled()
    }
    #[inline(always)]
    fn event(&self, event: &Event<'_>) {
        (**self).event(event);
    }
}

impl<H: Hal + ?Sized> Hal for &H {
    type Mmio = H::Mmio;
    type Dma = H::Dma;
}

/// A [`Hal`] with nothing behind it: the clock is stuck at zero, sleeping
/// resolves immediately, fences, logs and events do nothing.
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

impl<M, D> Clock for NopHal<M, D> {
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::ZERO
    }
}

impl<M, D> Sleep for NopHal<M, D> {
    type Delay<'a>
        = core::future::Ready<()>
    where
        Self: 'a;
    #[inline(always)]
    fn sleep(&self, _: Duration) -> Self::Delay<'_> {
        core::future::ready(())
    }
}

impl<M, D> Barrier for NopHal<M, D> {
    #[inline(always)]
    fn fence(&self, _: Fence) {}
}

impl<M, D> Diag for NopHal<M, D> {
    #[inline(always)]
    fn log(&self, _: Level, _: &'static str, _: fmt::Arguments<'_>) {}
    #[inline(always)]
    fn log_enabled(&self, _: Level) -> bool {
        false
    }
}

impl<M: Mmio, D: DmaBuffer> Hal for NopHal<M, D> {
    type Mmio = M;
    type Dma = D;
}

/// Log through a [`Diag`], formatting arguments only if the level is
/// enabled.
///
/// ```ignore
/// log!(hal, Warn, "controller reported CFS, resetting (csts={csts:#x})");
/// ```
///
/// expands to
///
/// ```ignore
/// if Diag::log_enabled(&hal, Level::Warn) {
///     Diag::log(&hal, Level::Warn, crate::DEVICE, format_args!("controller reported CFS, …"));
/// }
/// ```
///
/// The device name is the calling crate's `DEVICE` constant (`pub const
/// DEVICE: &str = "nvme";` in its `lib.rs`), so a message never starts
/// with a hand-typed `"nvme: "`: the sink prefixes or filters by device.
/// A crate that uses `log!` without declaring `DEVICE` fails to compile
/// with "cannot find value `DEVICE` in the crate root".
#[macro_export]
#[allow(clippy::crate_in_macro_def)] // `crate::DEVICE` is the caller's, by design
macro_rules! log {
    ($hal:expr, $level:ident, $($arg:tt)*) => {{
        let hal = &$hal;
        let level = $crate::hal::Level::$level;
        if $crate::hal::Diag::log_enabled(hal, level) {
            $crate::hal::Diag::log(hal, level, crate::DEVICE, format_args!($($arg)*));
        }
    }};
}

/// Drive a control-path future to completion by polling it in a loop.
///
/// Suitable for callers whose [`Sleep::sleep`] blocks (and so always
/// returns a ready future) or whose sleep is a no-op because the caller
/// busy-waits. Callers with a real executor should spawn the future there
/// instead; callers interleaving several futures use
/// [`exec::Task`](crate::exec::Task).
///
/// Uses a no-op waker; the future is polled again immediately whenever it
/// returns `Pending`, so a sleep that returns `Pending` without blocking will
/// spin. `on_pending` is called on every `Pending` so the caller can yield.
pub fn block_on<F: Future>(fut: F, mut on_pending: impl FnMut()) -> F::Output {
    use core::pin::pin;
    use core::task::Poll;
    let mut fut = pin!(fut);
    loop {
        match crate::exec::step(fut.as_mut()) {
            Poll::Ready(v) => return v,
            Poll::Pending => on_pending(),
        }
    }
}
