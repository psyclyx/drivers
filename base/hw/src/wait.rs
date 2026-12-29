//! Bounded polling: the one way a driver waits.
//!
//! For a fixed hardware delay such as a reset pulse, use [`delay`].
//! It only needs [`Sleep`] and measures the minimum on the caller's clock.
//!
//! Every bounded wait in every driver is one of these, each with a label
//! saying what it waits for and a [`Bound`] saying for how long:
//!
//! | Call | Waits until |
//! |------|-------------|
//! | [`until(hal, what, bound, probe)`](until) | the closure returns `Some` |
//! | [`field(hal, what, mmio, reg, field, want, bound)`](field()) | a register field reads `want` |
//! | [`bit(hal, what, mmio, reg, bit, want, bound)`](bit()) | a one-bit field is set or clear |
//! | [`backoff(hal, what, bound.backoff(max), probe)`](backoff()) | the closure returns `Some`, sleeping twice as long each time |
//! | [`Paced::start(hal, what, pace)`](Paced) | the driver's own loop calls `ready(v)`; each look is an awaited operation (a PHY read, an SD command, a codec verb) |
//!
//! The first three look with a register read or a sync closure. The last
//! two cover the other two shapes Linux has: a doubling poll interval
//! (`pci_dev_wait()`, `__mmc_poll_for_busy()`), described by a
//! [`Backoff`], and a condition that is itself an operation with its own
//! waits and errors, so each look is `async` and the loop stays the
//! driver's. `Paced` takes any [`Pace`] (a [`Bound`] polls at a fixed
//! interval, a [`Backoff`] doubles it); both report [`Event::Waited`]
//! like the others. A register in PCI configuration space is waited on
//! with [`field`]/[`bit`] through
//! [`pci::ConfigMmio`](crate::pci::ConfigMmio), so an all-ones read there
//! is `Gone` too.
//!
//! ```
//! use hw::time::{ms, us};
//! use hw::{ArrayMmio, Bound, Diag, NopHal, Reg, Sleep, hal::block_on, wait};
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
//!     let hal = NopHal::new();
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

use core::time::Duration;

use crate::bits::{Bits, Field, Register};
use crate::error::Timeout;
use crate::event::{Event, Label, Outcome};
use crate::hal::{Clock, Diag, Sleep};
use crate::mmio::{Access, Mmio, Reg};
use crate::time::Instant;

/// Hold for at least `duration`, e.g. between asserting and deasserting
/// reset. A [`Sleep::sleep`] can finish early, so sleep the remainder until
/// the clock reaches the deadline. Zero skips even the clock read.
///
/// This has no probe, timeout or [`Event::Waited`]. Use [`until`] or
/// [`bit`] when hardware reports completion. As with those waits the
/// caller's clock must advance. Deadlines saturate at the last [`Instant`].
#[inline]
pub async fn delay<H: Sleep + ?Sized>(hal: &H, duration: Duration) {
    if duration.is_zero() {
        return;
    }
    let mut now = hal.now();
    let deadline = now.saturating_add(duration);
    while now < deadline {
        hal.sleep(deadline.since(now)).await;
        now = hal.now();
    }
}

/// A minimum wait retained by the device across cancellation.
/// Start it at the hardware edge, then call [Self::finish] before the
/// next change, including on recovery. Use one monotonic clock throughout.
#[derive(Debug, Default)]
pub struct Delay(Instant);

impl Delay {
    /// No interval outstanding.
    pub const fn new() -> Self {
        Self(Instant::ZERO)
    }
    /// Start a minimum interval. A second constraint can extend it.
    pub fn arm(&mut self, now: Instant, duration: Duration) {
        if !duration.is_zero() {
            self.0 = self.0.max(now.saturating_add(duration));
        }
    }
    /// A delay was armed and has not yet been collected.
    pub const fn pending(&self) -> bool {
        self.0.as_nanos() != 0
    }
    /// Time left, including zero if the interval has elapsed.
    pub const fn remaining(&self, now: Instant) -> Duration {
        self.0.since(now)
    }
    /// Wait out the remainder. Dropping this future leaves the deadline
    /// intact, even after several interrupted waits.
    pub async fn finish<H: Sleep + ?Sized>(&mut self, hal: &H) {
        if self.pending() {
            delay(hal, self.remaining(hal.now())).await;
            self.0 = Instant::ZERO;
        }
    }
}

/// One step from any previous deadline covers arbitrarily many arms,
/// including durations larger than the clock range.
#[cfg(kani)]
#[kani::proof]
#[kani::solver(kissat)]
fn delay_retains_longer_interval() {
    let prior = Instant::from_nanos(kani::any());
    let now = Instant::from_nanos(kani::any());
    let ns: u32 = kani::any();
    kani::assume(ns < 1_000_000_000);
    let duration = Duration::new(kani::any(), ns);
    let mut delay = Delay(prior);
    delay.arm(now, duration);
    let end = now.saturating_add(duration);
    assert!(delay.0 >= prior);
    if duration.is_zero() || prior >= end {
        assert_eq!(delay.0, prior);
    } else {
        assert_eq!(delay.0, end);
    }
    assert_eq!(
        delay.pending(),
        prior != Instant::ZERO || !duration.is_zero()
    );
}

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

    /// Whether a wait can end immediately or has a positive interval
    /// between probes. Use this to validate driver tuning when a
    /// positive timeout must never become a tight polling loop.
    /// [`Bound::new`] still accepts zero intervals for deliberate spins.
    #[inline(always)]
    #[must_use]
    pub const fn is_paced(self) -> bool {
        self.limit.is_zero() || !self.poll.is_zero()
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

    /// The same limit, with a poll interval that starts at `poll` and
    /// doubles after every sleep until it reaches `max` (Linux
    /// `__mmc_poll_for_busy()`; `Duration::MAX` doubles without a cap, as
    /// `pci_dev_wait()` does). See [`Backoff`].
    #[inline(always)]
    #[must_use]
    pub const fn backoff(self, max: Duration) -> Backoff {
        Backoff { bound: self, max }
    }
}

/// How a wait paces its looks: the [`Bound`] it runs under, and the
/// interval after each sleep.
///
/// [`Bound`] polls at a fixed interval and [`Backoff`] doubles it; the
/// polling loop asks for nothing else, so a pace is two `Copy` fields and
/// a comparison, and the wait reports `bound()` in [`Event::Waited`].
pub trait Pace: Copy {
    /// The limit, and the first poll interval.
    fn bound(self) -> Bound;
    /// The interval to sleep after a sleep of `slept`.
    fn next(self, slept: Duration) -> Duration;
}

impl Pace for Bound {
    #[inline(always)]
    fn bound(self) -> Bound {
        self
    }
    #[inline(always)]
    fn next(self, _: Duration) -> Duration {
        self.poll
    }
}

/// A [`Bound`] whose poll interval doubles after every sleep until it
/// reaches `max`: look, sleep `poll`, look, sleep `2 * poll`, and so on.
/// Built with [`Bound::backoff`].
///
/// Linux uses this shape where a device may take seconds and a fixed
/// interval would mean thousands of looks: `pci_dev_wait()` and
/// `pci_bus_wait_rrs()` (1, 2, 4, .. ms over 60 s: 16 configuration
/// reads), `pci_wait_for_pending()` (100 ms, then 200, 400) and
/// `__mmc_poll_for_busy()` (from the command's period, doubling while
/// below 32.768 ms).
///
/// ```
/// use core::time::Duration;
/// use hw::wait::{Bound, Pace};
/// use hw::time::{ms, us};
///
/// // SD_APP_OP_COND_PERIOD_US, SD_APP_OP_COND_TIMEOUT_MS, udelay_max.
/// let acmd41 = Bound::new(ms(2000), ms(10)).backoff(us(32_768));
/// assert_eq!(acmd41.next(ms(10)), ms(20));
/// assert_eq!(acmd41.next(ms(20)), ms(40));   // doubles while below the cap
/// assert_eq!(acmd41.next(ms(40)), ms(40));   // then stays
/// // pci_dev_wait(): no cap.
/// let rrs = Bound::new(ms(60_000), ms(1)).backoff(Duration::MAX);
/// assert_eq!(rrs.next(ms(512)), ms(1024));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Backoff {
    /// The limit and the first interval.
    pub bound: Bound,
    /// The interval stops doubling once it reaches this (Linux's
    /// `udelay_max`).
    pub max: Duration,
}

impl Backoff {
    /// The interval after a sleep of `slept`: twice it while it is below
    /// `max` (saturating), else unchanged. A zero first interval stays
    /// zero.
    #[inline]
    #[must_use]
    pub const fn next_interval(self, slept: Duration) -> Duration {
        if slept.as_nanos() < self.max.as_nanos() {
            slept.saturating_mul(2)
        } else {
            slept
        }
    }
}

impl Pace for Backoff {
    #[inline(always)]
    fn bound(self) -> Bound {
        self.bound
    }
    #[inline(always)]
    fn next(self, slept: Duration) -> Duration {
        self.next_interval(slept)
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

/// A wait whose looks the driver writes itself: for conditions that are
/// operations with their own waits and errors (a PHY read over MDIO, an SD
/// command and its response, an HD Audio verb round trip, a UFS flag
/// query), which cannot be a sync [`until`] closure.
///
/// The driver keeps its loop and its `?`s; `Paced` keeps the clock, the
/// bound, the interval and the report:
///
/// ```ignore
/// let mut w = Paced::start(hal, Wait::X, t.x);   // reads the clock once
/// loop {
///     let st = self.read_status(hal).await?;     // any awaited operation
///     if done(st) {
///         return Ok(w.ready(st));                 // reports Ready
///     }
///     w.not_yet(st).await?;                       // sleeps, or Err(Waited) at the deadline
/// }
/// ```
///
/// * [`not_yet(last)`](Self::not_yet) sleeps the pace's next interval (cut
///   short at the deadline, so the final look lands on the bound), or, once
///   the deadline has passed, reports [`Outcome::TimedOut`] with `last` and
///   returns [`Waited::TimedOut`], which `?` turns into the crate's
///   `Error::Timeout { waiting_for, timeout }` with `timeout.last` set.
/// * [`ready(v)`](Self::ready) reports [`Outcome::Ready`] and hands `v`
///   back.
/// * Dropped any other way (an operation's `?` returned early, or the
///   future was dropped), it reports [`Outcome::Failed`]: every wait ends
///   in exactly one [`Event::Waited`], with no code at the early return.
///
/// It is a borrowed `hal`, the pace, two instants and an interval; it
/// costs the hand-written loop's clock reads (one at the start, one per
/// look), and builds an event only when [`Diag::events_enabled`]. Unlike a
/// closure-based form, the operation may borrow the driver mutably, and
/// the future stays `Send` whenever the driver's is.
///
/// Three shapes it replaces (each was a hand-written loop and timeout
/// that emitted no event):
///
/// ```
/// use hw::time::{ms, us};
/// use hw::wait::{Bound, Paced};
/// use hw::{NopHal, Sleep, Diag, ArrayMmio, hal::block_on};
///
/// pub const DEVICE: &str = "demo";
/// hw::errors! {
///     pub enum Wait {
///         PowerState { nid: u8 } => "node {nid} to reach its power state",
///         OpCond => "the card's power-up bit (ACMD41)",
///         Autoneg => "auto-negotiation to complete",
///     }
///     pub enum Fault { NoResponse => "no response" }
/// }
/// # /// A stand-in for a codec link, an SD host and an MDIO bus: every
/// # /// operation sleeps once (a real one waits for the device) and
/// # /// reports "done" from the third call on.
/// # struct Dev { calls: u32 }
/// # impl Dev {
/// #     async fn op<H: Sleep>(&mut self, hal: &H, done: u32, busy: u32) -> Result<u32> {
/// #         hal.sleep(us(10)).await;
/// #         self.calls += 1;
/// #         Ok(if self.calls >= 3 { done } else { busy })
/// #     }
/// #     async fn verb<H: Sleep>(&mut self, h: &H, _nid: u8, _v: u32) -> Result<u32> { self.op(h, 0x33, 0x03).await }
/// #     async fn app_cmd<H: Sleep>(&mut self, h: &H, _rca: u16) -> Result<()> { self.op(h, 0, 0).await.map(|_| ()) }
/// #     async fn cmd<H: Sleep>(&mut self, h: &H, _op: u8, ocr: u32) -> Result<u32> { self.op(h, OCR_BUSY | ocr, ocr).await }
/// #     async fn read<H: Sleep>(&mut self, h: &H, _reg: u32) -> Result<u32> { self.op(h, ANEGCOMPLETE, 0).await }
/// # }
/// # type Codec = Dev; type Host = Dev; type Phy = Dev;
/// # const GET_POWER_STATE: u32 = 0xf05; const ERROR: u32 = 1 << 8;
/// # const OCR_BUSY: u32 = 1 << 31; const BMSR: u32 = 1; const ANEGCOMPLETE: u32 = 1 << 5;
///
/// /// hda `snd_hdac_sync_power_state()`: each look is a verb round trip;
/// /// a codec error ends the wait (as ready) after a 20 ms pause.
/// async fn sync_power_state<H: Sleep + Diag>(hal: &H, codec: &mut Codec, nid: u8, target: u32) -> Result<u32> {
///     let mut w = Paced::start(hal, Wait::PowerState { nid }, Bound::new(ms(500), ms(1)));
///     loop {
///         let st = codec.verb(hal, nid, GET_POWER_STATE).await?;
///         if st & ERROR != 0 {
///             hal.sleep(ms(20)).await;
///             return Ok(w.ready(st));
///         }
///         if (st >> 4) & 0xf == target {
///             return Ok(w.ready(st));
///         }
///         w.not_yet(st).await?;
///     }
/// }
///
/// /// sdhci `mmc_send_app_op_cond()`: CMD55 + ACMD41 until the card's
/// /// power-up bit is set, with `__mmc_poll_for_busy()`'s doubling sleep.
/// async fn send_app_op_cond<H: Sleep + Diag>(hal: &H, host: &mut Host, ocr: u32) -> Result<u32> {
///     let pace = Bound::new(ms(2000), ms(10)).backoff(us(32_768));
///     let mut w = Paced::start(hal, Wait::OpCond, pace);
///     loop {
///         host.app_cmd(hal, 0).await?;
///         let r = host.cmd(hal, 41, ocr).await?;
///         if r & OCR_BUSY != 0 {
///             return Ok(w.ready(r));
///         }
///         w.not_yet(r).await?;
///     }
/// }
///
/// /// e1000e `e1000_wait_autoneg()`: BMSR read twice (its bits latch);
/// /// running out of time is not an error.
/// async fn wait_autoneg<H: Sleep + Diag>(hal: &H, phy: &mut Phy) -> Result<bool> {
///     let mut w = Paced::start(hal, Wait::Autoneg, Bound::new(ms(4500), ms(100)));
///     loop {
///         phy.read(hal, BMSR).await?;
///         let s = phy.read(hal, BMSR).await?;
///         if s & ANEGCOMPLETE != 0 {
///             return Ok(w.ready(true));
///         }
///         if w.not_yet(s).await.is_err() {
///             return Ok(false);
///         }
///     }
/// }
///
/// fn main() {
///     let hal = NopHal::new();
///     let dev = || Dev { calls: 0 };
///     assert_eq!(block_on(sync_power_state(&hal, &mut dev(), 1, 3), || {}), Ok(0x33));
///     assert_eq!(block_on(send_app_op_cond(&hal, &mut dev(), 0xff8000), || {}), Ok(OCR_BUSY | 0xff8000));
///     assert_eq!(block_on(wait_autoneg(&hal, &mut dev()), || {}), Ok(true));
/// }
/// ```
#[must_use = "a wait reports when it ends: call `ready` or `not_yet`"]
pub struct Paced<'h, H, W, P = Bound>
where
    H: Sleep + Diag + ?Sized,
    W: Label + Copy,
    P: Pace,
{
    hal: &'h H,
    what: W,
    pace: P,
    start: Instant,
    deadline: Instant,
    interval: Duration,
    ended: bool,
}

impl<'h, H, W, P> Paced<'h, H, W, P>
where
    H: Sleep + Diag + ?Sized,
    W: Label + Copy,
    P: Pace,
{
    /// Start a wait for `what` under `pace` (a [`Bound`] or a
    /// [`Backoff`]), now.
    #[inline]
    pub fn start(hal: &'h H, what: W, pace: P) -> Self {
        let start = hal.now();
        let bound = pace.bound();
        Self {
            hal,
            what,
            pace,
            start,
            deadline: bound.deadline(start),
            interval: bound.poll,
            ended: false,
        }
    }

    /// How long the wait has run so far (one clock read).
    #[inline]
    #[must_use]
    pub fn waited(&self) -> Duration {
        self.hal.now().since(self.start)
    }

    /// Has the deadline passed (one clock read)? For a loop that makes one
    /// last look after the bound before giving up (Linux
    /// `read_poll_timeout()`); [`not_yet`](Self::not_yet) checks the same
    /// thing itself.
    #[inline]
    #[must_use]
    pub fn expired(&self) -> bool {
        self.hal.now() >= self.deadline
    }

    /// The condition holds: report [`Outcome::Ready`] and return `v`.
    #[inline]
    pub fn ready<T>(mut self, v: T) -> T {
        self.end(Outcome::Ready);
        v
    }

    /// Not yet, having looked at `last` (a status register, an OCR):
    /// sleep until the next look, or, if the deadline has passed, report
    /// the timeout and return it with `last` as `timeout.last`.
    #[inline]
    pub async fn not_yet(&mut self, last: impl Into<u64>) -> Result<(), Waited<W>> {
        self.look_again(Some(last.into())).await
    }

    /// [`not_yet`](Self::not_yet) with no value worth reporting
    /// (`timeout.last` is `None`).
    #[inline]
    pub async fn not_yet_unread(&mut self) -> Result<(), Waited<W>> {
        self.look_again(None).await
    }

    /// [`not_yet`](Self::not_yet), sleeping `interval` (cut short at the
    /// deadline) instead of the pace's next interval: for a state machine
    /// that says how long it wants before its next step (ipmi's tick delay
    /// vs. its short delay) under one transaction bound. The pace's own
    /// schedule is left where it was.
    #[inline]
    pub async fn not_yet_in(
        &mut self,
        interval: Duration,
        last: impl Into<u64>,
    ) -> Result<(), Waited<W>> {
        self.look_again_in(Some(interval), Some(last.into())).await
    }

    /// [`not_yet_in`](Self::not_yet_in) with no value worth reporting.
    #[inline]
    pub async fn not_yet_unread_in(&mut self, interval: Duration) -> Result<(), Waited<W>> {
        self.look_again_in(Some(interval), None).await
    }

    async fn look_again(&mut self, last: Option<u64>) -> Result<(), Waited<W>> {
        self.look_again_in(None, last).await
    }

    async fn look_again_in(
        &mut self,
        interval: Option<Duration>,
        last: Option<u64>,
    ) -> Result<(), Waited<W>> {
        let now = self.hal.now();
        if now >= self.deadline {
            self.end(Outcome::TimedOut { last });
            return Err(Waited::TimedOut {
                what: self.what,
                timeout: Timeout {
                    after: self.pace.bound().limit,
                    last,
                },
            });
        }
        let sleep = if let Some(d) = interval {
            d
        } else {
            let d = self.interval;
            self.interval = self.pace.next(d);
            d
        }
        .min(self.deadline.since(now));
        self.hal.sleep(sleep).await;
        Ok(())
    }

    #[inline(always)]
    fn end(&mut self, outcome: Outcome) {
        self.ended = true;
        report(self.hal, &self.what, self.pace.bound(), self.start, outcome);
    }
}

impl<H, W, P> Drop for Paced<'_, H, W, P>
where
    H: Sleep + Diag + ?Sized,
    W: Label + Copy,
    P: Pace,
{
    /// Ended without `ready` or a timeout: an operation's error returned
    /// early, or the future was dropped.
    #[inline]
    fn drop(&mut self) {
        if !self.ended {
            report(
                self.hal,
                &self.what,
                self.pace.bound(),
                self.start,
                Outcome::Failed,
            );
        }
    }
}

/// Poll `probe` until it returns `Some`, sleeping `pace.bound.poll` and
/// then twice as long each time (up to `pace.max`), within
/// `pace.bound.limit`.
///
/// The deadline is on [`Clock::now`], as for every wait; the last sleep is
/// cut short at the deadline, so the final look lands exactly on the bound
/// (Linux's `pci_dev_wait()` makes its last look at the timeout too). On
/// timeout `timeout.last` is `None`, as for [`until`]. A doubling probe
/// that is itself `async` is a [`Paced`] with a [`Backoff`].
///
/// ```
/// use core::time::Duration;
/// use hw::time::ms;
/// use hw::{ArrayMmio, Bound, NopHal, hal::block_on, wait};
///
/// pub const DEVICE: &str = "demo";
/// hw::errors! { pub enum Wait { Ready => "the function to answer configuration reads" } }
///
/// /// `pci_dev_wait()`: poll `PCI_COMMAND` at 1, 2, 4, .. ms for 60 s
/// /// until it no longer reads as an error response.
/// async fn dev_wait(hal: &NopHal, cmd: impl Fn() -> u32) -> Result<()> {
///     let ready = Bound::new(ms(60_000), ms(1)).backoff(Duration::MAX);
///     Ok(wait::backoff(hal, Wait::Ready, ready, || (cmd() != u32::MAX).then_some(())).await?)
/// }
///
/// fn main() {
///     let hal = NopHal::new();
///     assert_eq!(block_on(dev_wait(&hal, || 0x0006), || {}), Ok(()));
/// }
/// ```
pub async fn backoff<H, W, T>(
    hal: &H,
    what: W,
    pace: Backoff,
    mut probe: impl FnMut() -> Option<T>,
) -> Result<T, Waited<W>>
where
    H: Sleep + Diag + ?Sized,
    W: Label + Copy,
{
    let mut w = Paced::start(hal, what, pace);
    loop {
        if let Some(v) = probe() {
            return Ok(w.ready(v));
        }
        w.not_yet_unread().await?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::array_mmio::ArrayMmio;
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

    type H = NopHal;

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

    /// The first sleeps can be interrupted, even immediately.
    struct Early {
        clock: TickHal,
        early: u32,
    }

    impl Clock for Early {
        fn now(&self) -> Instant {
            self.clock.now()
        }
    }

    impl Sleep for Early {
        type Delay<'a> = core::future::Ready<()>;

        fn sleep(&self, d: Duration) -> Self::Delay<'_> {
            let n = self.clock.sleeps.get();
            self.clock.sleep(if n < self.early { d / 2 } else { d })
        }
    }

    proptest! {
        #[test]
        fn overlapping_delays(a: u64, b: u64, first: u64, second: u64, now: u64) {
            let b = a.max(b);
            let now = b.max(now);
            let mut delay = Delay::new();
            delay.arm(Instant::from_nanos(a), Duration::from_nanos(first));
            delay.arm(Instant::from_nanos(b), Duration::from_nanos(second));
            let end = a.saturating_add(first).max(b.saturating_add(second));
            prop_assert_eq!(
                delay.remaining(Instant::from_nanos(now)),
                Duration::from_nanos(end.saturating_sub(now))
            );
            prop_assert_eq!(delay.pending(), first != 0 || second != 0);
        }

        #[test]
        fn delay_holds_across_early_wakes(start: u64, ns: u64, early in 0u32..8) {
            let h = Early { clock: TickHal::default(), early };
            h.clock.now.set(start);
            block_on(delay(&h, Duration::from_nanos(ns)), || {});
            prop_assert_eq!(h.now().as_nanos(), start.saturating_add(ns));
            prop_assert!(h.clock.sleeps.get() <= early + 1);
        }
    }

    #[test]
    fn interrupted_delay_keeps_the_latest_deadline() {
        struct Paused(Instant);
        impl Clock for Paused {
            fn now(&self) -> Instant {
                self.0
            }
        }
        impl Sleep for Paused {
            type Delay<'a> = core::future::Pending<()>;
            fn sleep(&self, _: Duration) -> Self::Delay<'_> {
                core::future::pending()
            }
        }
        let mut timer = Delay::new();
        timer.arm(Instant::ZERO, Duration::ZERO);
        assert!(!timer.pending());
        timer.arm(Instant::ZERO, ms(10));
        for now in [1, 3] {
            let h = Paused(Instant::ZERO + ms(now));
            let mut f = core::pin::pin!(timer.finish(&h));
            let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
            assert!(core::future::Future::poll(f.as_mut(), &mut cx).is_pending());
        }
        let h = Early {
            clock: TickHal::default(),
            early: 3,
        };
        h.clock.now.set(4_000_000);
        timer.arm(h.now(), ms(1));
        assert_eq!(timer.remaining(h.now()), ms(6));
        timer.arm(h.now(), ms(9));
        block_on(timer.finish(&h), || {});
        assert_eq!(h.now().as_nanos(), 13_000_000);
        assert!(!timer.pending());
        crate::testing::assert_send(&timer.finish(&NopHal));
    }

    #[test]
    fn delay_zero_and_last_instant() {
        let h = Early {
            clock: TickHal::default(),
            early: 2,
        };
        block_on(delay(&h, Duration::ZERO), || {});
        assert_eq!(h.clock.sleeps.get(), 0);
        h.clock.now.set(u64::MAX - 1);
        block_on(delay(&h, Duration::MAX), || {});
        assert_eq!(h.clock.sleeps.get(), 3);
        assert_eq!(h.now().as_nanos(), u64::MAX);
        crate::testing::assert_send(&delay(&NopHal, ms(1)));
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

    /// Linux `pci_wait_for_pending()`: looks at 0, 100, 300 and 700 ms.
    #[test]
    fn backoff_looks_on_linux_schedule_and_lands_on_the_bound() {
        let hal = TickHal::default();
        let looks = RefCell::new(Vec::new());
        let pace = Bound::new(ms(700), ms(100)).backoff(Duration::MAX);
        let r = block_on(
            backoff(&hal, W::Ready, pace, || {
                looks.borrow_mut().push(hal.now().as_nanos() / 1_000_000);
                None::<()>
            }),
            || {},
        );
        assert_eq!(*looks.borrow(), [0, 100, 300, 700]);
        assert_eq!(
            r,
            Err(Waited::TimedOut {
                what: W::Ready,
                timeout: Timeout::new(ms(700))
            })
        );
        assert_eq!(
            hal.events.borrow().last().unwrap(),
            "test: wait Ready timed out after 700ms (bound 700ms, poll 100ms)"
        );
        // Capped: 10, 20, 40, 40, .. ms (`__mmc_poll_for_busy`).
        let hal = TickHal::default();
        let looks = RefCell::new(Vec::new());
        let pace = Bound::new(ms(150), ms(10)).backoff(us(32_768));
        let r = block_on(
            backoff(&hal, W::Ready, pace, || {
                let t = hal.now().as_nanos() / 1_000_000;
                looks.borrow_mut().push(t);
                (t >= 100).then_some(t)
            }),
            || {},
        );
        assert_eq!(*looks.borrow(), [0, 10, 30, 70, 110]);
        assert_eq!(r, Ok(110));
    }

    /// A stand-in for an operation with its own waits: one sleep per call,
    /// a status that becomes ready on call `ready_at`, an error on call
    /// `fail_at`.
    struct Op {
        calls: u32,
        ready_at: u32,
        fail_at: u32,
    }
    impl Op {
        async fn status<H: Sleep>(&mut self, hal: &H) -> Result<u32, &'static str> {
            hal.sleep(us(10)).await;
            self.calls += 1;
            if self.calls == self.fail_at {
                return Err("command failed");
            }
            Ok(if self.calls >= self.ready_at { 1 } else { 0x40 })
        }
    }

    /// The probe's error type for these tests: a timeout or the op's own.
    #[derive(Debug, PartialEq)]
    enum E {
        Waited(Waited<W>),
        Op(&'static str),
    }
    impl From<Waited<W>> for E {
        fn from(w: Waited<W>) -> Self {
            Self::Waited(w)
        }
    }

    /// The driver-side loop `Paced` is for, over `Op`.
    async fn poll_op<H: Sleep + Diag, P: Pace>(hal: &H, op: &mut Op, pace: P) -> Result<u32, E> {
        let mut w = Paced::start(hal, W::Ready, pace);
        loop {
            let s = op.status(hal).await.map_err(E::Op)?;
            if s == 1 {
                return Ok(w.ready(s));
            }
            w.not_yet(s).await?;
        }
    }

    #[test]
    fn paced_borrows_mutably_and_reports_each_ending() {
        let b = Bound::new(ms(10), ms(1));
        let hal = TickHal::default();
        let mut op = Op {
            calls: 0,
            ready_at: 3,
            fail_at: 0,
        };
        assert_eq!(block_on(poll_op(&hal, &mut op, b), || {}), Ok(1));
        assert_eq!(op.calls, 3);
        assert_eq!(
            *hal.events.borrow(),
            ["test: wait Ready ready after 2.03ms (bound 10ms, poll 1ms)"]
        );

        // Never ready: the bound elapses on the clock, `last` is the status.
        let hal = TickHal::default();
        let mut op = Op {
            calls: 0,
            ready_at: u32::MAX,
            fail_at: 0,
        };
        let r = block_on(poll_op(&hal, &mut op, b), || {});
        assert_eq!(
            r,
            Err(E::Waited(Waited::TimedOut {
                what: W::Ready,
                timeout: Timeout {
                    after: ms(10),
                    last: Some(0x40)
                }
            }))
        );
        assert!(hal.now() >= Instant::from_nanos(10_000_000));
        assert_eq!(hal.events.borrow().len(), 1);
        assert!(hal.events.borrow()[0].contains("timed out"));
        assert!(hal.events.borrow()[0].ends_with("last 0x40)"));

        // The operation's error returns early through `?`: the drop
        // reports `Failed`, once.
        let hal = TickHal::default();
        let mut op = Op {
            calls: 0,
            ready_at: u32::MAX,
            fail_at: 2,
        };
        let r = block_on(poll_op(&hal, &mut op, b.backoff(ms(4))), || {});
        assert_eq!(r, Err(E::Op("command failed")));
        assert_eq!(op.calls, 2);
        assert_eq!(hal.events.borrow().len(), 1);
        assert!(hal.events.borrow()[0].contains("failed after"));

        // Unobserved: nothing built.
        let hal = H::new();
        let mut op = Op {
            calls: 0,
            ready_at: 1,
            fail_at: 0,
        };
        assert_eq!(block_on(poll_op(&hal, &mut op, b), || {}), Ok(1));
        let w = Paced::start(&hal, W::Ready, b);
        assert_eq!(w.waited(), Duration::ZERO);
        let mut w = Paced::start(&hal, W::Ready, Bound::new(Duration::ZERO, ms(1)));
        assert!(block_on(w.not_yet_unread(), || {}).is_err());
    }

    #[test]
    fn paced_sleeps_a_caller_chosen_interval_within_one_deadline() {
        let hal = TickHal::default();
        let b = Bound::new(ms(10), ms(1)).backoff(ms(8));
        let mut w = Paced::start(&hal, W::Ready, b);
        assert!(!w.expired());
        // Steps ask for 3 ms, then the pace's own 1 ms (not advanced by
        // the caller's interval), then 2 ms, then 3 ms twice; the last is
        // cut short at the deadline, and the next look times out.
        block_on(w.not_yet_in(ms(3), 1u8), || {}).unwrap();
        assert_eq!(hal.now(), Instant::from_nanos(3_000_000));
        block_on(w.not_yet(2u8), || {}).unwrap();
        assert_eq!(hal.now(), Instant::from_nanos(4_000_000));
        block_on(w.not_yet_unread_in(ms(3)), || {}).unwrap();
        block_on(w.not_yet_in(ms(5), 3u8), || {}).unwrap();
        assert_eq!(hal.now(), Instant::from_nanos(10_000_000));
        assert!(w.expired());
        let r = block_on(w.not_yet_in(ms(3), 4u8), || {});
        assert_eq!(
            r,
            Err(Waited::TimedOut {
                what: W::Ready,
                timeout: Timeout {
                    after: ms(10),
                    last: Some(4)
                }
            })
        );
        assert_eq!(hal.sleeps.get(), 4);
        assert_eq!(hal.events.borrow().len(), 1);
    }

    #[test]
    fn paced_and_backoff_futures_are_send_over_send_types() {
        use crate::testing::{ZeroMmio, assert_send};
        let hal = NopHal::new();
        let regs = ZeroMmio;
        let mut op = Op {
            calls: 0,
            ready_at: 1,
            fail_at: 0,
        };
        let fut = poll_op(&hal, &mut op, Bound::new(ms(1), us(1)));
        assert_send(&fut);
        assert_eq!(block_on(fut, || {}), Ok(1));
        let fut = backoff(
            &hal,
            W::Ready,
            Bound::new(ms(1), us(1)).backoff(ms(1)),
            || Some(regs.read32(0)),
        );
        assert_send(&fut);
        assert_eq!(block_on(fut, || {}), Ok(0));
    }

    proptest! {
        /// `next_interval` over the whole `Duration` range: never shrinks,
        /// doubles (saturating) only below the cap.
        #[test]
        fn backoff_interval(secs: u64, nanos in 0u32..1_000_000_000, max_secs: u64, max_nanos in 0u32..1_000_000_000) {
            let slept = Duration::new(secs, nanos);
            let b = Bound::new(Duration::ZERO, Duration::ZERO).backoff(Duration::new(max_secs, max_nanos));
            let next = b.next_interval(slept);
            prop_assert!(next >= slept);
            prop_assert_eq!(next, if slept < b.max { slept.saturating_mul(2) } else { slept });
        }
    }

    proptest! {
        /// A backoff wait under a clock that advances exactly by each sleep
        /// looks first at zero, last exactly at the limit, with intervals
        /// that never shrink, and no more often than a fixed-interval wait.
        #[test]
        fn backoff_schedule(limit in 0u64..100_000, poll in 1u64..1_000, max in 0u64..5_000) {
            let hal = TickHal::default();
            let looks = RefCell::new(Vec::new());
            let pace = Bound::new(Duration::from_nanos(limit), Duration::from_nanos(poll))
                .backoff(Duration::from_nanos(max));
            let r = block_on(backoff(&hal, W::Ready, pace, || {
                looks.borrow_mut().push(hal.now().as_nanos());
                None::<()>
            }), || {});
            prop_assert!(r.is_err());
            let looks = looks.into_inner();
            prop_assert_eq!(looks[0], 0);
            prop_assert_eq!(*looks.last().unwrap(), limit);
            prop_assert!(looks.len() as u64 <= pace.bound.max_probes().unwrap());
            let gaps: Vec<u64> = looks.windows(2).map(|w| w[1] - w[0]).collect();
            // Every gap but the last (cut at the deadline) is the schedule.
            for w in gaps.windows(2) {
                prop_assert!(w[1] >= w[0] || w[1] == *gaps.last().unwrap());
            }
        }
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
            prop_assert!(b.is_paced());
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
            prop_assert_eq!(b.is_paced(), limit == 0);
            prop_assert!(b.with_limit(Duration::ZERO).is_paced());
            prop_assert_eq!(b.max_probes(), None);
            prop_assert_eq!(b.with_limit(Duration::ZERO).limit, Duration::ZERO);
        }
    }
}
