//! # halos-sim
//!
//! A deterministic world for a pure driver to run in.
//!
//! * [`Bus`] is the device-visible memory: a set of allocated regions keyed
//!   by bus address. Drivers see pieces of it as [`SimDma`] buffers; device
//!   models read and write it directly.
//! * [`Device`] is the trait a device model implements: register reads and
//!   writes, a `tick` for time-driven behaviour, and the interrupt line or
//!   MSI-X vectors it asserts. Every call gets a [`Ctx`]: the bus (through
//!   `Deref`) and the current time, so a free-running counter is computed
//!   at the access. [`Presence`] is the vanish-and-bounds guard every model
//!   opens its register handlers with; [`regfile::DwordRegs`] is the
//!   access-width shim a model of a dword-addressed register file layers
//!   under it; [`pci::ConfigBytes`] is the function's configuration space
//!   (256 bytes, or 4 KiB with an extended list) for a model or test that
//!   needs one.
//! * [`Sim`] ties them together behind a virtual clock and implements
//!   [`Hal`], so the same driver code that would run against silicon runs
//!   against the model with time advancing only when the driver sleeps.
//!   Scenario tests allocate bus memory from [`DMA_BASE`].
//! * [`Bus::set_dma_route`] translates or denies device memory requests
//!   while preserving the physical backing and CPU trace.
//! * [`Bus::set_cpu_cache`] makes memory non-coherent: the CPU and device
//!   views differ until `sync_for_device` and `sync_for_cpu`.
//! * [`sweep`] shares the runs of an exhaustive test between the cores.
//! * [`Interruption`] pauses a provider before or after one effect to
//!   exercise cancellation recovery at every callback boundary.
//!
//! Every register access, fence, DMA access and sync, sleep, log line and
//! `hw` event is recorded as a [`probe::Record`], so tests can assert on
//! the exact sequence a driver emitted ([`trace`], [`Sim::events`]),
//! compare it to what Linux does, and run `probe`'s auditors over it
//! ([`Sim::records`]). [`Sim::trace`] is the register-and-fence view of
//! the same log.
//!
//! This crate uses `std` and is for tests, benchmarks, fuzzing and the wasm
//! demonstration. Nothing here is linked into a kernel.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod cache;
mod dma;
pub use dma::{DmaAccess, DmaFault, DmaPages};
mod interruption;
pub use interruption::Interruption;
pub mod pci;
pub mod regfile;
mod sweep;
pub use sweep::sweep;
pub mod trace;

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};
use std::time::Duration;

use hw::event::Event;
use hw::hal::{Barrier, Clock, Diag, Sleep};
pub use hw::{BusAddr, DmaBuffer, Fence, Hal, Instant, Level, Mmio};
use probe::{AsRecord, Dir, Dma, DmaOp, Io, Record, Sink, Stamped};

/// The tag a [`Sim`]'s register accesses carry in its [`records`](Sim::records).
pub const MMIO_TAG: probe::Tag = "mmio";
/// The tag a [`Sim`]'s DMA buffer accesses carry in its [`records`](Sim::records).
pub const DMA_TAG: probe::Tag = "dma";

/// Width of a register access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Width {
    /// 8 bits.
    W8,
    /// 16 bits.
    W16,
    /// 32 bits.
    W32,
    /// 64 bits.
    W64,
}

impl Width {
    /// Width in bytes.
    #[must_use]
    pub const fn bytes(self) -> usize {
        match self {
            Width::W8 => 1,
            Width::W16 => 2,
            Width::W32 => 4,
            Width::W64 => 8,
        }
    }
    /// Mask of the value bits.
    #[must_use]
    pub const fn mask(self) -> u64 {
        match self {
            Width::W64 => u64::MAX,
            w => (1u64 << (w.bytes() * 8)) - 1,
        }
    }
}

impl From<Width> for hw::regmap::Width {
    fn from(w: Width) -> Self {
        match w {
            Width::W8 => Self::W8,
            Width::W16 => Self::W16,
            Width::W32 => Self::W32,
            Width::W64 => Self::W64,
        }
    }
}

impl From<hw::regmap::Width> for Width {
    fn from(w: hw::regmap::Width) -> Self {
        match w {
            hw::regmap::Width::W8 => Self::W8,
            hw::regmap::Width::W16 => Self::W16,
            hw::regmap::Width::W32 => Self::W32,
            hw::regmap::Width::W64 => Self::W64,
        }
    }
}

/// Device-visible memory.
///
/// Regions are allocated with [`Bus::alloc`] and never freed (tests are
/// short). Reads and writes that touch unallocated memory or straddle a
/// region boundary panic, which is exactly the kind of bug a driver test
/// wants to surface loudly.
#[derive(Default)]
pub struct Bus {
    regions: BTreeMap<u64, Vec<u8>>,
    next: u64,
    route: Option<dma::Route>,
    cache: Option<cache::CpuCache>,
}

impl Bus {
    /// An empty bus whose first allocation lands at `base`.
    #[must_use]
    pub fn new(base: BusAddr) -> Self {
        Self {
            regions: BTreeMap::new(),
            next: base.0,
            route: None,
            cache: None,
        }
    }

    /// Allocate `len` zeroed bytes aligned to `align` (a power of two).
    pub fn alloc(&mut self, len: usize, align: u64) -> BusAddr {
        assert!(align.is_power_of_two());
        let addr = (self.next + align - 1) & !(align - 1);
        self.regions.insert(addr, vec![0; len]);
        self.next = addr + len as u64;
        BusAddr(addr)
    }

    /// Copy `dst.len()` bytes from the device address `addr`.
    /// Panics on a DMA fault. See [`Self::try_read`] for fault handling.
    pub fn read(&self, addr: BusAddr, dst: &mut [u8]) {
        self.try_read(addr, dst)
            .unwrap_or_else(|e| panic!("bus read at {addr:#x}+{} failed with {e:?}", dst.len()));
    }
    /// Copy `src` to the device address `addr`.
    /// Panics on a DMA fault. See [`Self::try_write`] for fault handling.
    pub fn write(&mut self, addr: BusAddr, src: &[u8]) {
        self.try_write(addr, src)
            .unwrap_or_else(|e| panic!("bus write at {addr:#x}+{} failed with {e:?}", src.len()));
    }
    /// Read a little-endian `u32`.
    pub fn read_u32_le(&self, addr: BusAddr) -> u32 {
        let mut b = [0; 4];
        self.read(addr, &mut b);
        u32::from_le_bytes(b)
    }
    /// Read a little-endian `u64`.
    pub fn read_u64_le(&self, addr: BusAddr) -> u64 {
        let mut b = [0; 8];
        self.read(addr, &mut b);
        u64::from_le_bytes(b)
    }
    /// Write a little-endian `u32`.
    pub fn write_u32_le(&mut self, addr: BusAddr, v: u32) {
        self.write(addr, &v.to_le_bytes());
    }
    /// Write a little-endian `u64`.
    pub fn write_u64_le(&mut self, addr: BusAddr, v: u64) {
        self.write(addr, &v.to_le_bytes());
    }
    /// Borrow a whole region by its physical base address.
    pub fn region(&self, base: BusAddr) -> &[u8] {
        &self.regions[&base.0]
    }
    /// Mutably borrow a whole region by its physical base address.
    pub fn region_mut(&mut self, base: BusAddr) -> &mut [u8] {
        self.regions.get_mut(&base.0).unwrap()
    }
}

/// The base of the bus memory scenario tests allocate from
/// (`Sim::new(model, DMA_BASE)`), so a trace reads the same in every crate.
pub const DMA_BASE: BusAddr = BusAddr(0x1000_0000);

/// What a device model is handed on every call: the [`Bus`] (through
/// `Deref`/`DerefMut`, so `cx.read(..)`/`cx.write(..)` DMA) and the
/// current virtual time.
///
/// A model whose registers run between ticks (a free-running counter, a
/// busy bit that settles with time) computes them from [`now`](Self::now)
/// at the access. A model whose register write arms an event sooner than
/// its next scheduled tick asks for a tick with [`wake_at`](Self::wake_at).
#[derive(Default)]
pub struct Ctx {
    bus: Bus,
    now: Instant,
    wake: Option<Instant>,
}

impl Ctx {
    /// A context over an empty bus whose first allocation lands at
    /// `dma_base`, at time zero. For unit tests of a model outside a
    /// [`Sim`].
    #[must_use]
    pub fn new(dma_base: BusAddr) -> Self {
        Self {
            bus: Bus::new(dma_base),
            now: Instant::ZERO,
            wake: None,
        }
    }
    /// The current virtual time.
    #[must_use]
    pub const fn now(&self) -> Instant {
        self.now
    }
    /// Set the time (for unit tests of a model outside a [`Sim`]; a `Sim`
    /// keeps it itself).
    pub fn set_now(&mut self, now: Instant) {
        self.now = now;
    }
    /// [`set_now`](Self::set_now), returning the context: `model.tick(cx.at(t))`.
    pub fn at(&mut self, now: Instant) -> &mut Self {
        self.now = now;
        self
    }
    /// Ask to be [`tick`](Device::tick)ed no later than `at` (in addition
    /// to whatever the last `tick` returned).
    pub fn wake_at(&mut self, at: Instant) {
        self.wake = Some(self.wake.map_or(at, |w| w.min(at)));
    }
    /// The bus.
    pub fn bus(&mut self) -> &mut Bus {
        &mut self.bus
    }
}

impl core::ops::Deref for Ctx {
    type Target = Bus;
    fn deref(&self) -> &Bus {
        &self.bus
    }
}
impl core::ops::DerefMut for Ctx {
    fn deref_mut(&mut self) -> &mut Bus {
        &mut self.bus
    }
}

/// A device model.
///
/// The model owns its registers and internal state. Every call gets a
/// [`Ctx`]: the [`Bus`] (through `Deref`, so it can DMA) and the current
/// virtual time. `tick` lets it make progress on its own time (complete
/// commands, raise link events); it returns when it next wants to be
/// ticked, if ever.
pub trait Device {
    /// Register read of `width` at `offset`. Return value is in the low bits.
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64;
    /// Register write of `width` at `offset`. `value` is in the low bits.
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64);
    /// Advance the model to `cx.now()`. Return the next time it wants a tick.
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let _ = cx;
        None
    }
    /// Is an interrupt asserted? Tests poll this to decide when to call the
    /// driver's interrupt handler. This is the device's one interrupt line
    /// (INTx, or MSI with one vector); for a device that emulates MSI-X it
    /// is "any vector" and [`asserted_vectors`](Self::asserted_vectors)
    /// says which.
    fn irq_asserted(&self) -> bool {
        false
    }
    /// The MSI-X vectors asserted right now, ascending, each once. A model
    /// with one interrupt line reports vector 0 when it is up (the
    /// default); a model that emulates MSI-X (nvme, e1000e, virtio) reports
    /// what its table routing says.
    fn asserted_vectors(&self) -> Vec<u16> {
        if self.irq_asserted() {
            vec![0]
        } else {
            Vec::new()
        }
    }
    /// Is `vector` asserted?
    fn vector_asserted(&self, vector: u16) -> bool {
        self.asserted_vectors().contains(&vector)
    }
}

/// Bring a model whose registers run between ticks up to `cx.now()` by
/// running its [`tick`](Device::tick), keeping the schedule it returns.
///
/// For a model that keeps time as state advanced by `tick` (rather than
/// computing it from `cx.now()` at the access); call it first thing in
/// `mmio_read` and `mmio_write`.
pub fn catch_up<D: Device + ?Sized>(device: &mut D, cx: &mut Ctx) {
    if let Some(t) = device.tick(cx) {
        cx.wake_at(t);
    }
}

/// Whether a model is still on the bus, and how big its register window
/// is: the guard every model's `mmio_read`/`mmio_write` opens with.
///
/// ```
/// use sim::{Presence, Width};
///
/// let mut p = Presence::new(0x100);
/// assert_eq!(p.guard(0x10, Width::W32), None); // handle it
/// assert_eq!(p.guard(0xfe, Width::W32), Some(0xffff_ffff)); // past the window
/// p.vanish();
/// assert_eq!(p.guard(0x10, Width::W16), Some(0xffff)); // gone: reads float high
/// assert!(!p.accepts(0x10, Width::W32)); // and writes go nowhere
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Presence {
    present: bool,
    size: usize,
}

impl Presence {
    /// Present, with a register window of `size` bytes.
    #[must_use]
    pub const fn new(size: usize) -> Self {
        Self {
            present: true,
            size,
        }
    }
    /// Leave the bus (surprise removal): every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.present = false;
    }
    /// Is the device still on the bus?
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.present
    }
    /// For a read: `Some(all ones)` if the device is gone or the access
    /// falls outside the window (what a bus returns for nothing there),
    /// `None` if the model should handle it.
    #[must_use]
    pub const fn guard(&self, offset: usize, width: Width) -> Option<u64> {
        if self.accepts(offset, width) {
            None
        } else {
            Some(width.mask())
        }
    }
    /// For a write: should the model handle it?
    #[must_use]
    pub const fn accepts(&self, offset: usize, width: Width) -> bool {
        self.present && offset.saturating_add(width.bytes()) <= self.size
    }
}

/// One recorded register access.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Access {
    /// A read that returned `value`.
    Read {
        /// Byte offset.
        offset: usize,
        /// Access width.
        width: Width,
        /// Value returned by the model.
        value: u64,
    },
    /// A write of `value`.
    Write {
        /// Byte offset.
        offset: usize,
        /// Access width.
        width: Width,
        /// Value written by the driver.
        value: u64,
    },
    /// A memory barrier.
    Fence(Fence),
}

impl fmt::Display for Access {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Access::Read {
                offset,
                width,
                value,
            } => write!(f, "rd{} {offset:#06x} -> {value:#x}", width.bytes() * 8),
            Access::Write {
                offset,
                width,
                value,
            } => write!(f, "wr{} {offset:#06x} <- {value:#x}", width.bytes() * 8),
            Access::Fence(k) => write!(f, "fence {k:?}"),
        }
    }
}

impl Access {
    /// The register-or-fence view of a record (`None` for DMA, sleeps,
    /// events and logs). Port accesses read as register accesses.
    #[must_use]
    pub fn from_record(r: &Record) -> Option<Self> {
        match r {
            Record::Mmio(io) | Record::Port(io) => Some(match io.dir {
                Dir::Read => Access::Read {
                    offset: io.offset,
                    width: io.width.into(),
                    value: io.value,
                },
                Dir::Write => Access::Write {
                    offset: io.offset,
                    width: io.width.into(),
                    value: io.value,
                },
            }),
            Record::Fence(k) => Some(Access::Fence(*k)),
            _ => None,
        }
    }
}

/// So `probe`'s queries and auditors run on [`Sim::trace`] directly.
impl AsRecord for Access {
    fn as_record(&self) -> Record {
        let io = |dir, offset, width: Width, value| {
            Record::Mmio(Io {
                tag: MMIO_TAG,
                dir,
                offset,
                width: width.into(),
                value,
            })
        };
        match *self {
            Access::Read {
                offset,
                width,
                value,
            } => io(Dir::Read, offset, width, value),
            Access::Write {
                offset,
                width,
                value,
            } => io(Dir::Write, offset, width, value),
            Access::Fence(k) => Record::Fence(k),
        }
    }
}

/// A [`Sink`] that keeps every record in a `Vec`: for a test that wraps
/// an effect with a `probe` adapter outside a [`Sim`].
#[derive(Default)]
pub struct VecSink(RefCell<Vec<Stamped>>);

impl VecSink {
    /// An empty sink.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    /// Everything recorded so far.
    #[must_use]
    pub fn records(&self) -> Vec<Stamped> {
        self.0.borrow().clone()
    }
    /// Forget everything.
    pub fn clear(&self) {
        self.0.borrow_mut().clear();
    }
}

impl Sink for VecSink {
    fn record(&self, at: Instant, r: &Record) {
        self.0.borrow_mut().push(Stamped { at, record: *r });
    }
}

struct Inner<D> {
    device: D,
    /// The bus and the current time, handed to the device on every call.
    cx: Ctx,
    /// Deadlines of sleeps currently pending.
    wakeups: Vec<Instant>,
    next_tick: Option<Instant>,
    trace: Vec<Stamped>,
    logs: Vec<(Level, &'static str, String)>,
    events: Vec<String>,
    tracing: bool,
}

impl<D> Inner<D> {
    /// Fold a model's [`Ctx::wake_at`] request into the schedule.
    fn take_wake(&mut self) {
        if let Some(w) = self.cx.wake.take() {
            self.next_tick = Some(self.next_tick.map_or(w, |n| n.min(w)));
        }
    }
}

/// A simulated environment: device model, bus memory and virtual clock.
///
/// `Sim` is a cheap handle (`Rc`); clone it freely. It implements [`Hal`]
/// with [`SimMmio`] as its register region type and [`SimDma`] as its
/// buffer type, records every [`Event`] (as its display line, see
/// [`events`](Self::events)) and every log line.
pub struct Sim<D> {
    inner: Rc<RefCell<Inner<D>>>,
}

impl<D> Clone for Sim<D> {
    fn clone(&self) -> Self {
        Self {
            inner: Rc::clone(&self.inner),
        }
    }
}

impl<D: Device> Sim<D> {
    /// A simulation around `device` with bus memory starting at `dma_base`
    /// (usually [`DMA_BASE`]).
    pub fn new(device: D, dma_base: BusAddr) -> Self {
        Self {
            inner: Rc::new(RefCell::new(Inner {
                device,
                cx: Ctx::new(dma_base),
                wakeups: Vec::new(),
                next_tick: Some(Instant::ZERO),
                trace: Vec::new(),
                logs: Vec::new(),
                events: Vec::new(),
                tracing: true,
            })),
        }
    }

    /// The register region of the device.
    #[must_use]
    pub fn mmio(&self) -> SimMmio<D> {
        SimMmio { sim: self.clone() }
    }

    /// Allocate a device-visible buffer.
    pub fn alloc(&self, len: usize, align: u64) -> SimDma<D> {
        let addr = self.inner.borrow_mut().cx.bus.alloc(len, align);
        SimDma {
            sim: self.clone(),
            addr,
            len,
        }
    }

    /// Run `f` with the device model and its [`Ctx`] (the bus, through
    /// `Deref`, and the current time).
    ///
    /// The host poking the model (injecting a frame, a fault, a byte) may
    /// arm time-driven behaviour, so an idle model (no tick scheduled) is
    /// scheduled to be ticked at the current time before virtual time next
    /// moves; see [`Device::tick`].
    pub fn with_device<R>(&self, f: impl FnOnce(&mut D, &mut Ctx) -> R) -> R {
        let mut i = self.inner.borrow_mut();
        let Inner { device, cx, .. } = &mut *i;
        let r = f(device, cx);
        i.take_wake();
        if i.next_tick.is_none() {
            i.next_tick = Some(i.cx.now);
        }
        r
    }

    /// Run `f` with the bus memory.
    pub fn with_bus<R>(&self, f: impl FnOnce(&mut Bus) -> R) -> R {
        f(&mut self.inner.borrow_mut().cx.bus)
    }

    /// Current virtual time.
    #[must_use]
    pub fn now(&self) -> Instant {
        self.inner.borrow().cx.now
    }

    /// A future that completes when virtual time reaches `now + d` (what
    /// [`Sleep::sleep`] returns; [`run`](Self::run) jumps time to it).
    pub fn sleep(&self, d: Duration) -> SimSleep<'_, D> {
        let deadline = self.now() + d;
        self.inner.borrow_mut().wakeups.push(deadline);
        self.record(Record::Sleep(d));
        SimSleep {
            sim: self,
            deadline,
        }
    }

    /// Advance virtual time to `to`, ticking the device as needed.
    pub fn advance_to(&self, to: Instant) {
        let mut i = self.inner.borrow_mut();
        while let Some(t) = i.next_tick.filter(|t| *t <= to) {
            i.cx.now = t.max(i.cx.now);
            let Inner { device, cx, .. } = &mut *i;
            let next = device.tick(cx);
            i.next_tick = next.filter(|n| *n > t);
            i.take_wake();
        }
        i.cx.now = i.cx.now.max(to);
    }

    /// Advance virtual time by `d`.
    pub fn advance(&self, d: Duration) {
        let to = self.now() + d;
        self.advance_to(to);
    }

    /// Let the device model make progress at the current time.
    pub fn tick(&self) {
        let now = self.now();
        self.advance_to(now);
        let mut i = self.inner.borrow_mut();
        let Inner { device, cx, .. } = &mut *i;
        let next = device.tick(cx);
        i.next_tick = next;
        i.take_wake();
    }

    /// Is the device asserting its interrupt (any vector)?
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.inner.borrow().device.irq_asserted()
    }

    /// The MSI-X vectors the device asserts ([`Device::asserted_vectors`]).
    #[must_use]
    pub fn asserted_vectors(&self) -> Vec<u16> {
        self.inner.borrow().device.asserted_vectors()
    }

    /// Drive a control-path future to completion.
    ///
    /// Whenever the future is pending, virtual time jumps to the earliest
    /// pending sleep deadline (ticking the device on the way). Panics if the
    /// future is pending with no sleep outstanding, which would mean the
    /// driver is waiting on something other than time.
    pub fn run<F: Future>(&self, fut: F) -> F::Output {
        let mut fut = std::pin::pin!(fut);
        let mut cx = Context::from_waker(std::task::Waker::noop());
        loop {
            // Give the device a chance to react to register writes before
            // the driver looks again.
            self.tick();
            if let Poll::Ready(v) = fut.as_mut().poll(&mut cx) {
                return v;
            }
            let next = {
                let mut i = self.inner.borrow_mut();
                let next = i
                    .wakeups
                    .iter()
                    .copied()
                    .min()
                    .expect("driver future pending without a sleep");
                i.wakeups.retain(|w| *w > next);
                next
            };
            self.advance_to(next);
        }
    }

    /// [`run`](Self::run) with a hang guard: `None` if `fut` is still
    /// pending once virtual time passes `now + limit` (a wait that never
    /// sees the device gone, a retry loop with no bound). Also `None`,
    /// rather than a panic, for a future pending on something other than
    /// time, since the guard's own sleep is always outstanding.
    ///
    /// The shape every surprise-removal sweep uses:
    ///
    /// ```ignore
    /// let r = sim.run_within(HANG, ctrl.enable(&sim)).expect("enable hung with the device gone");
    /// ```
    pub fn run_within<F: Future>(&self, limit: Duration, fut: F) -> Option<F::Output> {
        // The guard's wake-up, not recorded as a driver sleep.
        let at = self.now() + limit;
        self.inner.borrow_mut().wakeups.push(at);
        let deadline = SimSleep {
            sim: self,
            deadline: at,
        };
        self.run(async {
            let mut fut = std::pin::pin!(fut);
            let mut deadline = std::pin::pin!(deadline);
            std::future::poll_fn(|cx| {
                if let Poll::Ready(v) = fut.as_mut().poll(cx) {
                    return Poll::Ready(Some(v));
                }
                if deadline.as_mut().poll(cx).is_ready() {
                    return Poll::Ready(None);
                }
                Poll::Pending
            })
            .await
        })
    }

    /// Everything the driver has done to the registers so far, with its
    /// fences: the register view of [`records`](Self::records).
    #[must_use]
    pub fn trace(&self) -> Vec<Access> {
        self.inner
            .borrow()
            .trace
            .iter()
            .filter_map(|s| Access::from_record(&s.record))
            .collect()
    }
    /// Everything recorded so far, stamped with virtual time: register
    /// accesses (tag [`MMIO_TAG`]), fences, DMA buffer reads, writes and
    /// syncs (tag [`DMA_TAG`]), sleeps, events and log lines. What
    /// `probe::audit`, `probe::decode` and `probe::metrics` read.
    #[must_use]
    pub fn records(&self) -> Vec<Stamped> {
        self.inner.borrow().trace.clone()
    }
    /// Discard the recorded trace (all records).
    pub fn clear_trace(&self) {
        self.inner.borrow_mut().trace.clear();
    }
    /// Turn recording on or off (off for benchmarks).
    pub fn set_tracing(&self, on: bool) {
        self.inner.borrow_mut().tracing = on;
    }
    /// Log lines the driver has emitted (the message, without the device).
    #[must_use]
    pub fn logs(&self) -> Vec<(Level, String)> {
        self.inner
            .borrow()
            .logs
            .iter()
            .map(|(l, _, m)| (*l, m.clone()))
            .collect()
    }
    /// Log lines with the `DEVICE` of the crate that emitted each.
    #[must_use]
    pub fn device_logs(&self) -> Vec<(Level, &'static str, String)> {
        self.inner.borrow().logs.clone()
    }
    /// Every [`Event`] so far, as its one-line `Display`
    /// (`"nvme: wait NotReady timed out after 5ms (…)"`).
    #[must_use]
    pub fn events(&self) -> Vec<String> {
        self.inner.borrow().events.clone()
    }

    fn record(&self, r: Record) {
        let mut i = self.inner.borrow_mut();
        if i.tracing {
            let at = i.cx.now;
            i.trace.push(Stamped { at, record: r });
        }
    }

    fn record_io(&self, dir: Dir, offset: usize, width: Width, value: u64) {
        self.record(Record::Mmio(Io {
            tag: MMIO_TAG,
            dir,
            offset,
            width: width.into(),
            value,
        }));
    }

    fn read(&self, offset: usize, width: Width) -> u64 {
        let v = {
            let mut i = self.inner.borrow_mut();
            let Inner { device, cx, .. } = &mut *i;
            let v = device.mmio_read(cx, offset, width) & width.mask();
            i.take_wake();
            v
        };
        self.record_io(Dir::Read, offset, width, v);
        v
    }

    fn write(&self, offset: usize, width: Width, value: u64) {
        let value = value & width.mask();
        self.record_io(Dir::Write, offset, width, value);
        let mut i = self.inner.borrow_mut();
        let Inner { device, cx, .. } = &mut *i;
        device.mmio_write(cx, offset, width, value);
        i.take_wake();
        // A register write may arm time-driven behaviour (a timer, a
        // transmit FIFO); an idle model gets ticked at the current time
        // before virtual time next moves, so it can schedule its event.
        if i.next_tick.is_none() {
            i.next_tick = Some(i.cx.now);
        }
    }
}

impl<D: Device> Clock for Sim<D> {
    fn now(&self) -> Instant {
        self.inner.borrow().cx.now
    }
}

impl<D: Device> Sleep for Sim<D> {
    type Delay<'a>
        = SimSleep<'a, D>
    where
        Self: 'a;

    fn sleep(&self, d: Duration) -> SimSleep<'_, D> {
        Sim::sleep(self, d)
    }
}

impl<D: Device> Barrier for Sim<D> {
    fn fence(&self, fence: Fence) {
        self.record(Record::Fence(fence));
    }
}

/// A `probe` adapter may record into the simulation's own log, so a test
/// that wraps one effect (`probe::Traced::new(port, "uart", &sim)`) sees
/// it interleaved with everything else.
impl<D> Sink for Sim<D> {
    fn record(&self, at: Instant, r: &Record) {
        let mut i = self.inner.borrow_mut();
        if i.tracing {
            i.trace.push(Stamped { at, record: *r });
        }
    }
}

impl<D: Device> Diag for Sim<D> {
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {
        self.inner
            .borrow_mut()
            .logs
            .push((level, device, args.to_string()));
        self.record(Record::Log { level, device });
    }

    fn log_enabled(&self, _level: Level) -> bool {
        true
    }

    fn events_enabled(&self) -> bool {
        true
    }

    fn event(&self, event: &Event<'_>) {
        self.inner.borrow_mut().events.push(event.to_string());
        if let Some(r) = Record::from_event(event) {
            self.record(r);
        }
    }
}

/// The future [`Sim`]'s `sleep` returns: pending until virtual time
/// reaches its deadline, which [`Sim::run`] jumps to.
pub struct SimSleep<'a, D> {
    sim: &'a Sim<D>,
    deadline: Instant,
}

impl<D> Future for SimSleep<'_, D> {
    type Output = ();
    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        if self.sim.inner.borrow().cx.now >= self.deadline {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    }
}

/// The simulated device's register region.
pub struct SimMmio<D> {
    sim: Sim<D>,
}

impl<D> Clone for SimMmio<D> {
    fn clone(&self) -> Self {
        Self {
            sim: self.sim.clone(),
        }
    }
}

impl<D: Device> Mmio for SimMmio<D> {
    fn read32(&self, offset: usize) -> u32 {
        self.sim.read(offset, Width::W32) as u32
    }
    fn write32(&self, offset: usize, value: u32) {
        self.sim.write(offset, Width::W32, u64::from(value));
    }
    fn read16(&self, offset: usize) -> u16 {
        self.sim.read(offset, Width::W16) as u16
    }
    fn write16(&self, offset: usize, value: u16) {
        self.sim.write(offset, Width::W16, u64::from(value));
    }
    fn read8(&self, offset: usize) -> u8 {
        self.sim.read(offset, Width::W8) as u8
    }
    fn write8(&self, offset: usize, value: u8) {
        self.sim.write(offset, Width::W8, u64::from(value));
    }
    fn read64(&self, offset: usize) -> u64 {
        self.sim.read(offset, Width::W64)
    }
    fn write64(&self, offset: usize, value: u64) {
        self.sim.write(offset, Width::W64, value);
    }
}

/// A buffer in simulated bus memory. Every CPU read, write and sync of it
/// is recorded (tag [`DMA_TAG`]).
pub struct SimDma<D> {
    sim: Sim<D>,
    addr: BusAddr,
    len: usize,
}

impl<D: Device> SimDma<D> {
    fn record(&self, op: DmaOp, offset: usize, len: usize, value: Option<u64>) {
        self.sim.record(Record::Dma(Dma {
            tag: DMA_TAG,
            op,
            base: self.addr,
            offset,
            len,
            value,
        }));
    }
}

impl<D: Device> DmaBuffer for SimDma<D> {
    // Match probe::TracedDma. Record the operation the driver issued, so
    // clearing a large reservation does not create a trace per 64 bytes.
    fn zero(&mut self, offset: usize, len: usize) {
        if len == 0 {
            return;
        }
        let end = offset.checked_add(len).expect("DMA range overflow");
        assert!(end <= self.len, "DMA zero out of bounds");
        self.record(DmaOp::Write, offset, len, (len <= 8).then_some(0));
        let mut inner = self.sim.inner.borrow_mut();
        inner.cx.bus.cpu_zero(self.addr, offset, len);
    }
    fn sync_for_device(&self, offset: usize, len: usize) {
        self.record(DmaOp::SyncForDevice, offset, len, None);
        let mut inner = self.sim.inner.borrow_mut();
        inner.cx.bus.cpu_clean(self.addr, offset, len);
    }
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        self.record(DmaOp::SyncForCpu, offset, len, None);
        let mut inner = self.sim.inner.borrow_mut();
        inner.cx.bus.cpu_invalidate(self.addr, offset, len);
    }
    fn bus_addr(&self) -> BusAddr {
        self.addr
    }
    fn len(&self) -> usize {
        self.len
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        let end = offset.checked_add(dst.len()).expect("DMA range overflow");
        assert!(end <= self.len, "DMA read out of bounds");
        let mut inner = self.sim.inner.borrow_mut();
        inner.cx.bus.cpu_read(self.addr, offset, dst);
        drop(inner);
        self.record(DmaOp::Read, offset, dst.len(), Dma::small_value(dst));
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        let end = offset.checked_add(src.len()).expect("DMA range overflow");
        assert!(end <= self.len, "DMA write out of bounds");
        self.record(DmaOp::Write, offset, src.len(), Dma::small_value(src));
        let mut inner = self.sim.inner.borrow_mut();
        inner.cx.bus.cpu_write(self.addr, offset, src);
    }
}

/// A device model with a flat array of 32-bit registers and no behaviour.
///
/// Useful as a starting point and for testing the harness itself.
#[derive(Debug, Clone)]
pub struct FlatRegs {
    /// Register bytes.
    pub bytes: Vec<u8>,
}

impl FlatRegs {
    /// `len` bytes of zeroed registers.
    #[must_use]
    pub fn new(len: usize) -> Self {
        Self {
            bytes: vec![0; len],
        }
    }
}

impl Device for FlatRegs {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        let mut b = [0u8; 8];
        let n = width.bytes();
        b[..n].copy_from_slice(&self.bytes[offset..offset + n]);
        u64::from_le_bytes(b)
    }
    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        let n = width.bytes();
        self.bytes[offset..offset + n].copy_from_slice(&value.to_le_bytes()[..n]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::wait::{Bound, until};

    #[derive(Debug, Clone, Copy)]
    struct Ready;
    impl hw::Label for Ready {
        const DEVICE: &'static str = "sim";
        fn name(&self) -> &'static str {
            "Ready"
        }
    }
    const TEN_MS: Bound = Bound::new(Duration::from_millis(10), Duration::from_millis(1));

    #[test]
    fn mmio_roundtrip_and_trace() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let m = sim.mmio();
        m.write32(8, 0xdead_beef);
        assert_eq!(m.read32(8), 0xdead_beef);
        assert_eq!(m.read16(10), 0xdead);
        assert_eq!(m.read8(8), 0xef);
        assert_eq!(sim.trace().len(), 4);
    }

    #[test]
    fn records_cover_dma_syncs_sleeps_and_adapters() {
        let sim = Sim::new(FlatRegs::new(64), DMA_BASE);
        let mut d = sim.alloc(64, 64);
        d.write_u32_le(4, 9);
        d.sync_for_device(0, 64);
        sim.fence(Fence::DmaWrite);
        sim.mmio().write32(0, 1);
        d.sync_for_cpu(4, 4);
        assert_eq!(d.read_u32_le(4), 9);
        sim.run(Sleep::sleep(&sim, Duration::from_millis(1)));
        // An adapter recording into the simulation's log.
        Sink::record(&sim, sim.now(), &Record::Fence(Fence::Full));
        let r = sim.records();
        let ops: Vec<_> = r
            .iter()
            .filter_map(|s| s.record.dma().map(|d| d.op))
            .collect();
        assert_eq!(
            ops,
            [
                DmaOp::Write,
                DmaOp::SyncForDevice,
                DmaOp::SyncForCpu,
                DmaOp::Read
            ]
        );
        assert_eq!(r[0].record.dma().unwrap().addr(), DMA_BASE.0 + 4);
        assert!(
            r.iter()
                .any(|s| s.record == Record::Sleep(Duration::from_millis(1)))
        );
        // `trace()` is still the register-and-fence view.
        assert_eq!(
            sim.trace(),
            [
                Access::Fence(Fence::DmaWrite),
                Access::Write {
                    offset: 0,
                    width: Width::W32,
                    value: 1
                },
                Access::Fence(Fence::Full)
            ]
        );
        assert_eq!(probe::audit::fences(&r, &[]).count(), 0);
        assert_eq!(probe::audit::sync(&r, &[]).count(), 0);
        sim.clear_trace();
        assert_eq!(sim.records(), []);
    }

    #[test]
    fn bulk_zero_covers_the_entire_range() {
        let sim = Sim::new(FlatRegs::new(64), DMA_BASE);
        let mut d = sim.alloc(4096, 4096);
        d.write_bytes(0, &[0xff; 4096]);
        sim.clear_trace();
        d.zero(1, 4094);
        d.zero(4096, 0);
        let trace = sim.records();
        assert_eq!(trace.len(), 1);
        let op = trace[0].record.dma().unwrap();
        assert_eq!(
            (op.op, op.offset, op.len, op.value),
            (DmaOp::Write, 1, 4094, None)
        );
        d.sync_for_device(1, 2000);
        d.sync_for_device(2002, 2093);
        sim.fence(Fence::DmaWrite);
        assert!(matches!(
            probe::audit::sync(&sim.records(), &[]).next(),
            Some(probe::audit::Unsynced::Write { addr, .. }) if addr == DMA_BASE.0 + 2001
        ));
        let mut data = [0; 4096];
        sim.with_device(|_, cx| cx.read(DMA_BASE, &mut data));
        assert_eq!((data[0], data[4095]), (0xff, 0xff));
        assert!(data[1..4095].iter().all(|&x| x == 0));
        sim.clear_trace();
        d.zero(4088, 8);
        assert_eq!(sim.records()[0].record.dma().unwrap().value, Some(0));
    }

    #[test]
    fn dma_and_bus_agree() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let mut d = sim.alloc(4096, 4096);
        assert!(d.bus_addr().is_aligned(4096));
        d.write_u64_le(16, 0x0123_4567_89ab_cdef);
        assert_eq!(
            sim.with_bus(|b| b.read_u64_le(d.bus_addr().offset(16))),
            0x0123_4567_89ab_cdef
        );
        assert_eq!(d.read_u32_le(20), 0x0123_4567);
    }

    #[test]
    fn run_within_returns_in_time_or_none() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let ms = Duration::from_millis;
        assert_eq!(sim.run_within(ms(5), async { 7 }), Some(7));
        let s2 = sim.clone();
        let late = async move { Sleep::sleep(&s2, ms(3)).await };
        assert_eq!(sim.run_within(ms(5), late), Some(()));
        assert_eq!(sim.now(), Instant::from_nanos(3_000_000));
        // Never ready: polls forever, but the guard ends it at the limit.
        let s3 = sim.clone();
        let hang = async move {
            loop {
                Sleep::sleep(&s3, ms(1)).await;
            }
        };
        assert_eq!(sim.run_within(ms(10), hang), None::<()>);
        assert_eq!(sim.now(), Instant::from_nanos(13_000_000));
        // Pending on nothing at all: `None`, not `run`'s panic.
        assert_eq!(sim.run_within(ms(1), std::future::pending::<()>()), None);
        // The guard is not a driver sleep.
        assert_eq!(
            sim.records()
                .iter()
                .filter(|s| matches!(s.record, Record::Sleep(_)))
                .count(),
            1 + 11, // `late`, then `hang` at 3, 4, .., 13 ms
        );
    }

    #[test]
    fn virtual_time_only_moves_on_sleep() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let r: Result<(), _> = sim.run(until(&sim, Ready, TEN_MS, || None));
        assert!(r.is_err());
        // 10ms timeout with 1ms polls: deadline is observed on the clock.
        assert!(sim.now() >= Instant::from_nanos(10_000_000));
        assert!(sim.now() < Instant::from_nanos(12_000_000));
    }

    #[test]
    fn wait_for_sees_late_condition() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let m = sim.mmio();
        let s2 = sim.clone();
        let fut = async {
            // Simulate the device flipping a bit after 3ms by poking it from the probe.
            until(&s2, Ready, TEN_MS, || {
                if s2.now() >= Instant::from_nanos(3_000_000) {
                    m.write32(0, 1);
                }
                (m.read32(0) == 1).then_some(())
            })
            .await
        };
        assert!(sim.run(fut).is_ok());
        assert!(sim.now() >= Instant::from_nanos(3_000_000));
        assert!(sim.now() < Instant::from_nanos(5_000_000));
    }

    /// A free-running counter computed from `cx.now()` at the access, and a
    /// ticked counter that only moves at its scheduled tick.
    struct Counter {
        ticked: Instant,
        armed: Option<Instant>,
    }
    impl Device for Counter {
        fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, _: Width) -> u64 {
            match offset {
                0 => cx.now().as_nanos(),
                _ => self.ticked.as_nanos(),
            }
        }
        fn mmio_write(&mut self, cx: &mut Ctx, _: usize, _: Width, v: u64) {
            let at = cx.now() + Duration::from_nanos(v);
            self.armed = Some(at);
            cx.wake_at(at);
        }
        fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
            self.ticked = cx.now();
            self.armed.filter(|a| *a > cx.now())
        }
    }

    #[test]
    fn models_see_the_current_time_at_the_access() {
        let sim = Sim::new(
            Counter {
                ticked: Instant::ZERO,
                armed: None,
            },
            BusAddr(0),
        );
        sim.advance(Duration::from_nanos(1234));
        assert_eq!(sim.mmio().read32(0), 1234);
        assert_eq!(sim.mmio().read32(4), 0, "no tick was scheduled");
        // A write that arms an event gets the model ticked then.
        sim.mmio().write32(0, 100);
        sim.advance(Duration::from_nanos(150));
        assert_eq!(sim.mmio().read32(4), 1334);
    }

    #[test]
    fn events_and_device_logs_are_recorded() {
        use hw::Label;
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        enum W {
            Ready,
        }
        impl Label for W {
            const DEVICE: &'static str = "flat";
            fn name(&self) -> &'static str {
                "Ready"
            }
        }
        let sim = Sim::new(FlatRegs::new(64), DMA_BASE);
        let m = sim.mmio();
        let r = sim.run(hw::wait::bit(
            &sim,
            W::Ready,
            &m,
            hw::Reg::<u32>::new(0),
            hw::Field::bit(0),
            true,
            hw::Bound::new(Duration::from_millis(2), Duration::from_millis(1)),
        ));
        assert!(r.is_err());
        assert_eq!(
            sim.events(),
            ["flat: wait Ready timed out after 2ms (bound 2ms, poll 1ms, last 0x0)"]
        );
        Diag::log(&sim, Level::Info, "flat", format_args!("hello"));
        assert_eq!(sim.logs(), [(Level::Info, "hello".into())]);
        assert_eq!(sim.device_logs()[0].1, "flat");
    }
}
