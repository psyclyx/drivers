//! Bounded polling: the one way a driver waits.
//!
//! Every bounded wait in every driver is one of three calls, each with a
//! label saying what it waits for and a [`Bound`] saying for how long:
//!
//! | Call | Waits until |
//! |------|-------------|
//! | [`until(hal, what, bound, probe)`](until) | the closure returns `Some` |
//! | [`field(hal, what, mmio, reg, field, want, bound)`](field()) | a register field reads `want` |
//! | [`bit(hal, what, mmio, reg, bit, want, bound)`](bit()) | a one-bit field is set or clear |
//!
//! ```
//! use hw::time::{ms, us};
//! use hw::{ArrayMmio, Bound, Diag, NopHal, Reg, Sleep, dma::HostDma, hal::block_on, wait};
//!
//! pub const DEVICE: &str = "demo";
//! hw::errors! {
//!     pub enum Wait { Ready => "CSTS.RDY to set" }
//! }
//! hw::bitfield! {
//!     pub struct Csts(u32) { RDY: [0], CFS: [1] }
//! }
//! const CSTS: Reg<Csts> = Reg::new(0x1c);
//!
//! /// `nvme_wait_ready()`: CSTS.RDY == 1 within the bound.
//! async fn wait_ready<H: Sleep + Diag>(hal: &H, regs: &ArrayMmio<8>) -> Result<Csts> {
//!     let ready = Bound::new(ms(500), us(100));
//!     Ok(wait::bit(hal, Wait::Ready, regs, CSTS, Csts::RDY, true, ready).await?)
//! }
//!
//! fn main() {
//!     let hal = NopHal::<ArrayMmio<8>, HostDma<[u8; 0]>>::new();
//!     let regs = ArrayMmio::<8>::new();
//!     regs.set_word(0x1c, 1);
//!     assert_eq!(block_on(wait_ready(&hal, &regs), || {}), Ok(Csts(1)));
//!     regs.set_word(0x1c, u32::MAX); // the device left the bus
//!     assert_eq!(block_on(wait_ready(&hal, &regs), || {}), Err(Error::Gone));
//! }
//! ```
//!
//! With a closure probe:
//!
//! ```ignore
//! let c = wait::until(hal, Wait::Counting, t.counting, || {
//!     let c = self.read_count(channel);
//!     (c != first).then_some(c)
//! }).await?;
//! ```
//!
//! Each returns `Result<T, Waited<W>>`, and a driver's error type (from
//! [`errors!`](crate::errors)) converts a [`Waited`] with `?`: a timeout
//! becomes `Error::Timeout { waiting_for, timeout }`, an all-ones register
//! read becomes `Error::Gone`. At the end of every wait, whatever the
//! outcome, an observing caller gets [`Event::Waited`] with the label,
//! the bound, the elapsed time and the last register value, so drivers do
//! not log their own timeouts.
//!
//! The probe runs once before the first sleep and once more after the
//! deadline passes, so a condition that becomes true at the last moment is
//! still seen. The deadline is measured on [`Clock::now`], never by
//! counting sleeps, so a sleep that returns early or late changes only the
//! polling rate, not the bound.
//!
//! The pre-label calls ([`wait_for`], [`wait_field`], [`wait_bit`] with
//! two `Duration`s and [`WaitError`]) remain as deprecated shims until
//! every driver has moved over.

use core::time::Duration;

use crate::bits::{Bits, Field, Register};
use crate::error::Timeout;
use crate::event::{Event, Label, Outcome};
use crate::hal::{Clock, Diag, Hal, Sleep};
use crate::mmio::{Access, Mmio, Reg};
use crate::time::Instant;

/// How long a wait may take, and how often it looks.
///
/// One `Bound` replaces a `x`/`x_poll` pair in a `Timeouts` table:
///
/// ```
/// use hw::Bound;
/// use hw::time::{ms, us};
///
/// pub struct Timeouts {
///     /// `nvme_wait_ready()`: CSTS.RDY, polled every 100 µs.
///     pub ready: Bound,
/// }
/// impl Timeouts {
///     pub const LINUX: Self = Self { ready: Bound::new(ms(500), us(100)) };
/// }
/// # let _ = Timeouts::LINUX;
/// ```
///
/// `poll` is an upper bound on how stale the driver's view may get, not a
/// schedule: a [`Sleep`] may return early.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Bound {
    /// Give up once this much time has passed since the wait began.
    pub limit: Duration,
    /// Sleep this long between looks.
    pub poll: Duration,
}

impl Bound {
    /// Wait at most `limit`, looking every `poll`.
    #[inline(always)]
    #[must_use]
    pub const fn new(limit: Duration, poll: Duration) -> Self {
        Self { limit, poll }
    }

    /// The same poll interval with a different limit (for limits computed
    /// from device registers, such as NVMe `CAP.TO`).
    #[inline(always)]
    #[must_use]
    pub const fn with_limit(self, limit: Duration) -> Self {
        Self { limit, ..self }
    }

    /// The instant a wait started at `start` gives up, saturating at the end
    /// of time.
    #[inline(always)]
    #[must_use]
    pub const fn deadline(self, start: Instant) -> Instant {
        start.saturating_add(self.limit)
    }

    /// The most probes a wait under this bound makes when every sleep
    /// lasts at least `poll`: one per sleep before the deadline (at most
    /// `ceil(limit / poll)`) plus the first and the last. `None` when
    /// `poll` is zero, where only the clock bounds the loop.
    #[must_use]
    pub const fn max_probes(self) -> Option<u64> {
        let poll = nanos(self.poll);
        if poll == 0 {
            return None;
        }
        // The deadline saturates at the end of time, so a limit beyond
        // `u64::MAX` ns waits no longer than `u64::MAX` ns.
        Some(nanos(self.limit).div_ceil(poll).saturating_add(2))
    }
}

/// `d` in nanoseconds, saturating at `u64::MAX` (584 years).
const fn nanos(d: Duration) -> u64 {
    let n = d.as_nanos();
    if n > u64::MAX as u128 {
        u64::MAX
    } else {
        n as u64
    }
}

/// Why a labelled wait gave up. Converts into a driver's error with `?`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Waited<W> {
    /// The bound elapsed without the condition holding.
    TimedOut {
        /// What was waited for.
        what: W,
        /// The bound that elapsed and the last value read.
        timeout: Timeout,
    },
    /// A register read all ones: the device is no longer answering (Linux
    /// `xhci_handshake` returns `-ENODEV`, `nvme_wait_ready` checks
    /// `csts == ~0`). Reported at once, not after the bound.
    Gone {
        /// What was waited for.
        what: W,
    },
}

impl<W: Copy> Waited<W> {
    /// What was waited for.
    #[inline]
    pub const fn what(&self) -> W {
        match self {
            Self::TimedOut { what, .. } | Self::Gone { what } => *what,
        }
    }
}

impl<W: core::fmt::Display> core::fmt::Display for Waited<W> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TimedOut { what, timeout } => write!(f, "{timeout} waiting for {what}"),
            Self::Gone { what } => write!(
                f,
                "device not responding (register reads all ones) waiting for {what}"
            ),
        }
    }
}

impl<W: core::fmt::Debug + core::fmt::Display> core::error::Error for Waited<W> {}

/// The polling loop every wait shares. `None` means the deadline passed.
#[inline]
async fn poll_until<H: Sleep + ?Sized, T>(
    hal: &H,
    deadline: Instant,
    poll: Duration,
    probe: &mut impl FnMut() -> Option<T>,
) -> Option<T> {
    loop {
        if let Some(v) = probe() {
            return Some(v);
        }
        if hal.now() >= deadline {
            return probe();
        }
        hal.sleep(poll).await;
    }
}

/// Report a finished wait to an observing caller.
#[inline(always)]
fn report<H: Clock + Diag + ?Sized, W: Label>(
    hal: &H,
    what: &W,
    bound: Bound,
    start: Instant,
    outcome: Outcome,
) {
    if hal.events_enabled() {
        hal.event(&Event::Waited {
            device: W::DEVICE,
            what: what.name(),
            bound,
            elapsed: hal.now().since(start),
            outcome,
        });
    }
}

/// Poll `probe` until it returns `Some`, within `bound`.
///
/// On timeout the error carries no register value (`timeout.last` is
/// `None`); a probe that reads a register and must treat all ones as a
/// departed device either uses [`field`] or checks for it itself.
pub async fn until<H, W, T>(
    hal: &H,
    what: W,
    bound: Bound,
    mut probe: impl FnMut() -> Option<T>,
) -> Result<T, Waited<W>>
where
    H: Sleep + Diag + ?Sized,
    W: Label,
{
    let start = hal.now();
    let r = poll_until(hal, bound.deadline(start), bound.poll, &mut probe).await;
    let outcome = if r.is_some() {
        Outcome::Ready
    } else {
        Outcome::TimedOut { last: None }
    };
    report(hal, &what, bound, start, outcome);
    r.ok_or(Waited::TimedOut {
        what,
        timeout: Timeout::new(bound.limit),
    })
}

/// Poll `reg` until `field` reads `want`, within `bound`. Returns the
/// register value that satisfied the wait.
///
/// A read of all ones is [`Waited::Gone`] at once: every register a driver
/// polls this way (a status or control register) has reserved bits that
/// read as zero on a live device, so all ones can only mean the device is
/// gone. Linux `xhci_handshake()` / `nvme_wait_ready()`. On timeout,
/// `timeout.last` is the last value read.
#[allow(clippy::too_many_arguments)]
pub async fn field<H, W, M, T>(
    hal: &H,
    what: W,
    mmio: &M,
    reg: Reg<T>,
    field: Field<T::Raw>,
    want: T::Raw,
    bound: Bound,
) -> Result<T, Waited<W>>
where
    H: Sleep + Diag + ?Sized,
    W: Label,
    M: Mmio,
    T: Access + Register,
    T::Raw: Into<u64>,
{
    let start = hal.now();
    let mut last: Option<T::Raw> = None;
    let r = poll_until(hal, bound.deadline(start), bound.poll, &mut || {
        let v: T = mmio.read(reg);
        last = Some(v.raw());
        if v.is_all_ones() {
            return Some(None);
        }
        (v.raw().get(field) == want).then_some(Some(v))
    })
    .await;
    match r {
        Some(Some(v)) => {
            report(hal, &what, bound, start, Outcome::Ready);
            Ok(v)
        }
        Some(None) => {
            report(hal, &what, bound, start, Outcome::Gone);
            Err(Waited::Gone { what })
        }
        None => {
            let last = last.map(Into::into);
            report(hal, &what, bound, start, Outcome::TimedOut { last });
            Err(Waited::TimedOut {
                what,
                timeout: Timeout {
                    after: bound.limit,
                    last,
                },
            })
        }
    }
}

/// [`field`] for a single-bit field: wait until it is set (`want ==
/// true`) or clear.
#[allow(clippy::too_many_arguments)]
#[inline]
pub async fn bit<H, W, M, T>(
    hal: &H,
    what: W,
    mmio: &M,
    reg: Reg<T>,
    bit: Field<T::Raw>,
    want: bool,
    bound: Bound,
) -> Result<T, Waited<W>>
where
    H: Sleep + Diag + ?Sized,
    W: Label,
    M: Mmio,
    T: Access + Register,
    T::Raw: Into<u64>,
{
    let want = if want {
        T::Raw::low_mask(1)
    } else {
        T::Raw::ZERO
    };
    field(hal, what, mmio, reg, bit, want, bound).await
}

// ---------------------------------------------------------------------------
// Pre-label shims. Kept, unchanged in behaviour, until every driver uses the
// labelled forms above; they emit no events.
// ---------------------------------------------------------------------------

/// Poll `probe` until it returns `Some`, sleeping `interval` between
/// attempts, for at most `timeout`.
#[deprecated(note = "use `hw::wait::until(hal, Wait::X, Bound::new(timeout, interval), probe)`")]
pub async fn wait_for<H: Hal + ?Sized, T>(
    hal: &H,
    timeout: Duration,
    interval: Duration,
    mut probe: impl FnMut() -> Option<T>,
) -> Result<T, Timeout> {
    let deadline = hal.now() + timeout;
    loop {
        if let Some(v) = probe() {
            return Ok(v);
        }
        if hal.now() >= deadline {
            return probe().ok_or(Timeout::new(timeout));
        }
        hal.sleep(interval).await;
    }
}

/// Why the deprecated [`wait_field`] gave up. The labelled waits return
/// [`Waited`] instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitError {
    /// The bound elapsed with the field never reading the wanted value.
    Timeout(Timeout),
    /// The register read as all ones: the device is no longer answering on
    /// the bus. Reported at once, not after the timeout.
    Gone,
}

impl core::fmt::Display for WaitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Timeout(t) => write!(f, "{t}"),
            Self::Gone => f.write_str("device not responding (register reads all ones)"),
        }
    }
}

impl core::error::Error for WaitError {}

/// Poll `reg` on `mmio` every `interval` until `field` reads `want`, for
/// at most `timeout`; all ones is [`WaitError::Gone`] at once.
#[deprecated(note = "use `hw::wait::field(hal, Wait::X, mmio, reg, field, want, bound)`")]
#[allow(deprecated)]
pub async fn wait_field<H: Hal + ?Sized, M: Mmio, T: Access + Register>(
    hal: &H,
    mmio: &M,
    reg: Reg<T>,
    field: Field<T::Raw>,
    want: T::Raw,
    timeout: Duration,
    interval: Duration,
) -> Result<T, WaitError> {
    match wait_for(hal, timeout, interval, || {
        let v: T = mmio.read(reg);
        if v.is_all_ones() {
            return Some(Err(WaitError::Gone));
        }
        (v.raw().get(field) == want).then_some(Ok(v))
    })
    .await
    {
        Ok(r) => r,
        Err(t) => Err(WaitError::Timeout(t)),
    }
}

/// [`wait_field`] for a single-bit field.
#[deprecated(note = "use `hw::wait::bit(hal, Wait::X, mmio, reg, bit, want, bound)`")]
#[allow(deprecated)]
#[inline]
pub async fn wait_bit<H: Hal + ?Sized, M: Mmio, T: Access + Register>(
    hal: &H,
    mmio: &M,
    reg: Reg<T>,
    bit: Field<T::Raw>,
    want: bool,
    timeout: Duration,
    interval: Duration,
) -> Result<T, WaitError> {
    let want = if want {
        T::Raw::low_mask(1)
    } else {
        T::Raw::ZERO
    };
    wait_field(hal, mmio, reg, bit, want, timeout, interval).await
}

#[cfg(test)]
#[allow(deprecated)]
mod tests {
    use super::*;
    use crate::array_mmio::ArrayMmio;
    use crate::dma::HostDma;
    use crate::event::tests::W;
    use crate::hal::{Barrier, Fence, NopHal, block_on};
    use crate::time::{ms, us};
    use core::cell::{Cell, RefCell};
    use proptest::prelude::*;
    use std::string::{String, ToString};
    use std::vec::Vec;

    crate::bitfield! {
        struct Sts(u32) {
            RDY: [0],
            SHST: [2..4],
        }
    }
    const STS: Reg<Sts> = Reg::new(4);

    type H = NopHal<ArrayMmio<4>, HostDma<Vec<u8>>>;

    /// A clock that advances by exactly the requested sleep (`NopHal`'s is
    /// stuck at zero, so a non-zero bound would never elapse against it),
    /// recording events.
    #[derive(Default)]
    struct TickHal {
        now: Cell<u64>,
        sleeps: Cell<u32>,
        events: RefCell<Vec<String>>,
    }
    impl Clock for TickHal {
        fn now(&self) -> Instant {
            Instant::from_nanos(self.now.get())
        }
    }
    impl Sleep for TickHal {
        type Delay<'a> = core::future::Ready<()>;
        fn sleep(&self, d: Duration) -> Self::Delay<'_> {
            self.now.set(self.now.get() + d.as_nanos() as u64);
            self.sleeps.set(self.sleeps.get() + 1);
            core::future::ready(())
        }
    }
    impl Barrier for TickHal {
        fn fence(&self, _: Fence) {}
    }
    impl Diag for TickHal {
        fn events_enabled(&self) -> bool {
            true
        }
        fn event(&self, e: &Event<'_>) {
            self.events.borrow_mut().push(e.to_string());
        }
    }
    impl Hal for TickHal {
        type Mmio = ArrayMmio<4>;
        type Dma = HostDma<Vec<u8>>;
    }

    #[test]
    fn field_already_there_returns_the_register() {
        let hal = TickHal::default();
        let m = ArrayMmio::<4>::new();
        m.set_word(4, 0b1001);
        let b = Bound::new(Duration::ZERO, Duration::ZERO);
        let v = block_on(bit(&hal, W::Ready, &m, STS, Sts::RDY, true, b), || {}).unwrap();
        assert_eq!(v, Sts(0b1001));
        let v = block_on(field(&hal, W::Ready, &m, STS, Sts::SHST, 2, b), || {}).unwrap();
        assert_eq!(v.get(Sts::SHST), 2);
        assert_eq!(
            hal.events.borrow()[0],
            "test: wait Ready ready after 0ns (bound 0ns, poll 0ns)"
        );
    }

    #[test]
    fn never_there_times_out_with_the_bound() {
        let hal = TickHal::default();
        let m = ArrayMmio::<4>::new();
        m.set_word(4, 0b100);
        let r = block_on(
            bit(
                &hal,
                W::Ready,
                &m,
                STS,
                Sts::RDY,
                true,
                Bound::new(ms(7), ms(1)),
            ),
            || {},
        );
        assert_eq!(
            r,
            Err(Waited::TimedOut {
                what: W::Ready,
                timeout: Timeout {
                    after: ms(7),
                    last: Some(0b100)
                }
            })
        );
        assert_eq!(hal.now(), Instant::from_nanos(7_000_000));
        assert_eq!(
            hal.events.borrow().last().unwrap(),
            "test: wait Ready timed out after 7ms (bound 7ms, poll 1ms, last 0x4)"
        );
        // Waiting for clear on a zero register is immediate.
        m.set_word(4, 0);
        let b = Bound::new(Duration::ZERO, Duration::ZERO);
        assert!(block_on(bit(&hal, W::Ready, &m, STS, Sts::RDY, false, b), || {}).is_ok());
    }

    #[test]
    fn all_ones_is_gone_not_timeout() {
        let hal = TickHal::default();
        let m = ArrayMmio::<4>::new();
        m.set_word(4, u32::MAX);
        let b = Bound::new(ms(1000), Duration::ZERO);
        let r = block_on(bit(&hal, W::Ready, &m, STS, Sts::RDY, true, b), || {});
        assert_eq!(r, Err(Waited::Gone { what: W::Ready }));
        assert_eq!(hal.sleeps.get(), 0);
        // Raw registers work the same way.
        let r = block_on(
            bit(
                &hal,
                W::Ready,
                &m,
                Reg::<u32>::new(4),
                Field::bit(5),
                true,
                b,
            ),
            || {},
        );
        assert_eq!(r, Err(Waited::Gone { what: W::Ready }));
        assert!(hal.events.borrow()[0].contains("found the device gone"));
    }

    #[test]
    fn until_sees_a_late_condition_and_counts_sleeps_on_the_clock() {
        let hal = TickHal::default();
        let r = block_on(
            until(&hal, W::Ready, Bound::new(ms(10), ms(1)), || {
                (hal.now() >= Instant::from_nanos(3_000_000)).then_some(7)
            }),
            || {},
        );
        assert_eq!(r, Ok(7));
        assert_eq!(hal.sleeps.get(), 3);
        let r = block_on(
            until(&hal, W::Ready, Bound::new(ms(2), ms(1)), || None::<()>),
            || {},
        );
        assert_eq!(
            r,
            Err(Waited::TimedOut {
                what: W::Ready,
                timeout: Timeout::new(ms(2))
            })
        );
    }

    #[test]
    fn unobserved_waits_build_no_events() {
        let hal = H::new();
        let m = ArrayMmio::<4>::new();
        let b = Bound::new(Duration::ZERO, Duration::ZERO);
        assert!(block_on(bit(&hal, W::Ready, &m, STS, Sts::RDY, false, b), || {}).is_ok());
    }

    #[test]
    fn shims_behave_as_before() {
        let hal = TickHal::default();
        let m = ArrayMmio::<4>::new();
        let r = block_on(wait_bit(&hal, &m, STS, Sts::RDY, true, ms(7), ms(1)), || {});
        assert_eq!(r, Err(WaitError::Timeout(Timeout::new(ms(7)))));
        assert!(hal.events.borrow().is_empty(), "shims emit no events");
        m.set_word(4, u32::MAX);
        let r = block_on(wait_field(&hal, &m, STS, Sts::SHST, 1, ms(1), us(1)), || {});
        assert_eq!(r, Err(WaitError::Gone));
        assert!(std::format!("{}", WaitError::Gone).contains("all ones"));
    }

    #[test]
    fn waited_displays_like_the_error_it_becomes() {
        #[derive(Debug, Clone, Copy)]
        struct What;
        impl core::fmt::Display for What {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("CSTS.RDY")
            }
        }
        let w = Waited::TimedOut {
            what: What,
            timeout: Timeout {
                after: ms(5),
                last: Some(0x1),
            },
        };
        assert_eq!(
            w.to_string(),
            "timed out after 5ms (last read 0x1) waiting for CSTS.RDY"
        );
    }

    proptest! {
        /// Simulate the loop with a clock that advances by at least `poll`
        /// per sleep: it probes at most `max_probes` times and ends no
        /// earlier than the deadline.
        #[test]
        fn probes_are_bounded(limit in 0u64..10_000, poll in 1u64..1_000, extra in 0u64..100) {
            let b = Bound::new(Duration::from_nanos(limit), Duration::from_nanos(poll));
            let deadline = b.deadline(Instant::ZERO).as_nanos();
            let (mut now, mut probes) = (0u64, 0u64);
            loop {
                probes += 1;
                if now >= deadline { probes += 1; break; }
                now += poll + extra;
            }
            prop_assert!(probes <= b.max_probes().unwrap());
            prop_assert!(now >= limit);
        }

        #[test]
        fn deadline_saturates(start: u64, limit: u64) {
            let b = Bound::new(Duration::from_nanos(limit), Duration::ZERO);
            prop_assert_eq!(
                b.deadline(Instant::from_nanos(start)).as_nanos(),
                start.saturating_add(limit)
            );
            prop_assert_eq!(b.max_probes(), None);
            prop_assert_eq!(b.with_limit(Duration::ZERO).limit, Duration::ZERO);
        }
    }
}
