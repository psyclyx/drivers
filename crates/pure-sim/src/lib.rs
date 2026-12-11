//! # pure-sim
//!
//! A deterministic world for a pure driver to run in.
//!
//! * [`Bus`] is the device-visible memory: a set of allocated regions keyed
//!   by bus address. Drivers see pieces of it as [`SimDma`] buffers; device
//!   models read and write it directly.
//! * [`Device`] is the trait a device model implements: register reads and
//!   writes with full access to the bus, a `tick` for time-driven
//!   behaviour, and the interrupt line or MSI-X vectors it asserts.
//!   [`regfile::DwordRegs`] is the access-width shim a model of a
//!   dword-addressed register file layers under it; [`pci::ConfigBytes`]
//!   is the function's configuration space for a model or test that
//!   needs one.
//! * [`Sim`] ties them together behind a virtual clock and implements
//!   [`Hal`], so the same driver code that would run against silicon runs
//!   against the model with time advancing only when the driver sleeps.
//!
//! Every register access and log line is recorded, so tests can assert on
//! the exact sequence a driver emitted ([`trace`]) and compare it to what
//! Linux does.
//!
//! This crate uses `std` and is for tests, benchmarks, fuzzing and the wasm
//! demonstration. Nothing here is linked into a kernel.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod pci;
pub mod regfile;
pub mod trace;

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};
use std::time::Duration;

pub use pure_hw::{BusAddr, DmaBuffer, Fence, Hal, Instant, Level, Mmio};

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
}

impl Bus {
    /// An empty bus whose first allocation lands at `base`.
    #[must_use]
    pub fn new(base: BusAddr) -> Self {
        Self {
            regions: BTreeMap::new(),
            next: base.0,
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

    fn locate(&self, addr: BusAddr, len: usize) -> (u64, usize) {
        let (base, region) = self
            .regions
            .range(..=addr.0)
            .next_back()
            .unwrap_or_else(|| panic!("bus access to unmapped address {addr:#x}"));
        let off = (addr.0 - base) as usize;
        assert!(
            off + len <= region.len(),
            "bus access at {addr:#x}+{len} overruns region at {base:#x} (len {})",
            region.len()
        );
        (*base, off)
    }

    /// Copy `dst.len()` bytes from `addr`.
    pub fn read(&self, addr: BusAddr, dst: &mut [u8]) {
        let (base, off) = self.locate(addr, dst.len());
        dst.copy_from_slice(&self.regions[&base][off..off + dst.len()]);
    }
    /// Copy `src` to `addr`.
    pub fn write(&mut self, addr: BusAddr, src: &[u8]) {
        let (base, off) = self.locate(addr, src.len());
        self.regions.get_mut(&base).unwrap()[off..off + src.len()].copy_from_slice(src);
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
    /// Borrow a whole region by its base address.
    pub fn region(&self, base: BusAddr) -> &[u8] {
        &self.regions[&base.0]
    }
    /// Mutably borrow a whole region by its base address.
    pub fn region_mut(&mut self, base: BusAddr) -> &mut [u8] {
        self.regions.get_mut(&base.0).unwrap()
    }
}

/// A device model.
///
/// The model owns its registers and internal state. It is handed the
/// [`Bus`] on every call so it can DMA. `tick` lets it make progress on its
/// own time (complete commands, raise link events); it returns when it next
/// wants to be ticked, if ever.
pub trait Device {
    /// Register read of `width` at `offset`. Return value is in the low bits.
    fn mmio_read(&mut self, bus: &mut Bus, offset: usize, width: Width) -> u64;
    /// Register write of `width` at `offset`. `value` is in the low bits.
    fn mmio_write(&mut self, bus: &mut Bus, offset: usize, width: Width, value: u64);
    /// Advance the model to `now`. Return the next time it wants a tick.
    fn tick(&mut self, bus: &mut Bus, now: Instant) -> Option<Instant> {
        let _ = (bus, now);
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
    /// Do register values depend on the current time between scheduled
    /// ticks (a free-running counter: the Arm generic timer's `CNTVCT`)?
    /// If so, [`Sim`] ticks the model at the current time before every
    /// register access, so a read sees the counter *now*. Default `false`.
    fn clocked(&self) -> bool {
        false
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

struct Inner<D> {
    device: D,
    bus: Bus,
    now: Instant,
    /// Deadlines of sleeps currently pending.
    wakeups: Vec<Instant>,
    next_tick: Option<Instant>,
    trace: Vec<Access>,
    logs: Vec<(Level, String)>,
    tracing: bool,
}

/// A simulated environment: device model, bus memory and virtual clock.
///
/// `Sim` is a cheap handle (`Rc`); clone it freely. It implements [`Hal`]
/// with [`SimMmio`] as its register region type and [`SimDma`] as its
/// buffer type.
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
    /// A simulation around `device` with bus memory starting at `dma_base`.
    pub fn new(device: D, dma_base: BusAddr) -> Self {
        Self {
            inner: Rc::new(RefCell::new(Inner {
                device,
                bus: Bus::new(dma_base),
                now: Instant::ZERO,
                wakeups: Vec::new(),
                next_tick: Some(Instant::ZERO),
                trace: Vec::new(),
                logs: Vec::new(),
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
        let addr = self.inner.borrow_mut().bus.alloc(len, align);
        SimDma {
            sim: self.clone(),
            addr,
            len,
        }
    }

    /// Run `f` with the device model and bus.
    ///
    /// The host poking the model (injecting a frame, a fault, a byte) may
    /// arm time-driven behaviour, so an idle model (no tick scheduled) is
    /// scheduled to be ticked at the current time before virtual time next
    /// moves; see [`Device::tick`].
    pub fn with_device<R>(&self, f: impl FnOnce(&mut D, &mut Bus) -> R) -> R {
        let mut i = self.inner.borrow_mut();
        let Inner { device, bus, .. } = &mut *i;
        let r = f(device, bus);
        if i.next_tick.is_none() {
            i.next_tick = Some(i.now);
        }
        r
    }

    /// Run `f` with the bus memory.
    pub fn with_bus<R>(&self, f: impl FnOnce(&mut Bus) -> R) -> R {
        f(&mut self.inner.borrow_mut().bus)
    }

    /// Current virtual time.
    #[must_use]
    pub fn now(&self) -> Instant {
        self.inner.borrow().now
    }

    /// Advance virtual time to `to`, ticking the device as needed.
    pub fn advance_to(&self, to: Instant) {
        let mut i = self.inner.borrow_mut();
        while let Some(t) = i.next_tick.filter(|t| *t <= to) {
            i.now = t.max(i.now);
            let Inner {
                device, bus, now, ..
            } = &mut *i;
            let next = device.tick(bus, *now);
            i.next_tick = next.filter(|n| *n > t);
        }
        i.now = i.now.max(to);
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
        let Inner {
            device, bus, now, ..
        } = &mut *i;
        let next = device.tick(bus, *now);
        i.next_tick = next;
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

    /// Everything the driver has done to the registers so far.
    #[must_use]
    pub fn trace(&self) -> Vec<Access> {
        self.inner.borrow().trace.clone()
    }
    /// Discard the recorded trace.
    pub fn clear_trace(&self) {
        self.inner.borrow_mut().trace.clear();
    }
    /// Turn access recording on or off (off for benchmarks).
    pub fn set_tracing(&self, on: bool) {
        self.inner.borrow_mut().tracing = on;
    }
    /// Log lines the driver has emitted.
    #[must_use]
    pub fn logs(&self) -> Vec<(Level, String)> {
        self.inner.borrow().logs.clone()
    }

    fn record(&self, a: Access) {
        let mut i = self.inner.borrow_mut();
        if i.tracing {
            i.trace.push(a);
        }
    }

    fn read(&self, offset: usize, width: Width) -> u64 {
        let v = {
            let mut i = self.inner.borrow_mut();
            let Inner {
                device,
                bus,
                now,
                next_tick,
                ..
            } = &mut *i;
            if device.clocked() {
                *next_tick = device.tick(bus, *now);
            }
            device.mmio_read(bus, offset, width) & width.mask()
        };
        self.record(Access::Read {
            offset,
            width,
            value: v,
        });
        v
    }

    fn write(&self, offset: usize, width: Width, value: u64) {
        let value = value & width.mask();
        self.record(Access::Write {
            offset,
            width,
            value,
        });
        let mut i = self.inner.borrow_mut();
        let Inner {
            device,
            bus,
            now,
            next_tick,
            ..
        } = &mut *i;
        if device.clocked() {
            *next_tick = device.tick(bus, *now);
        }
        device.mmio_write(bus, offset, width, value);
        // A register write may arm time-driven behaviour (a timer, a
        // transmit FIFO); an idle model gets ticked at the current time
        // before virtual time next moves, so it can schedule its event.
        if i.next_tick.is_none() {
            i.next_tick = Some(i.now);
        }
    }
}

impl<D: Device> Hal for Sim<D> {
    type Mmio = SimMmio<D>;
    type Dma = SimDma<D>;

    fn now(&self) -> Instant {
        self.inner.borrow().now
    }

    fn sleep(&self, d: Duration) -> impl Future<Output = ()> + '_ {
        let deadline = self.now() + d;
        self.inner.borrow_mut().wakeups.push(deadline);
        Sleep {
            sim: self,
            deadline,
        }
    }

    fn fence(&self, fence: Fence) {
        self.record(Access::Fence(fence));
    }

    fn log(&self, level: Level, args: fmt::Arguments<'_>) {
        self.inner.borrow_mut().logs.push((level, args.to_string()));
    }

    fn log_enabled(&self, _level: Level) -> bool {
        true
    }
}

struct Sleep<'a, D> {
    sim: &'a Sim<D>,
    deadline: Instant,
}

impl<D> Future for Sleep<'_, D> {
    type Output = ();
    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        if self.sim.inner.borrow().now >= self.deadline {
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

/// A buffer in simulated bus memory.
pub struct SimDma<D> {
    sim: Sim<D>,
    addr: BusAddr,
    len: usize,
}

impl<D: Device> DmaBuffer for SimDma<D> {
    fn bus_addr(&self) -> BusAddr {
        self.addr
    }
    fn len(&self) -> usize {
        self.len
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        assert!(offset + dst.len() <= self.len, "DMA read out of bounds");
        self.sim
            .inner
            .borrow()
            .bus
            .read(self.addr.offset(offset as u64), dst);
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        assert!(offset + src.len() <= self.len, "DMA write out of bounds");
        self.sim
            .inner
            .borrow_mut()
            .bus
            .write(self.addr.offset(offset as u64), src);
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
    fn mmio_read(&mut self, _bus: &mut Bus, offset: usize, width: Width) -> u64 {
        let mut b = [0u8; 8];
        let n = width.bytes();
        b[..n].copy_from_slice(&self.bytes[offset..offset + n]);
        u64::from_le_bytes(b)
    }
    fn mmio_write(&mut self, _bus: &mut Bus, offset: usize, width: Width, value: u64) {
        let n = width.bytes();
        self.bytes[offset..offset + n].copy_from_slice(&value.to_le_bytes()[..n]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::wait::wait_for;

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
    fn virtual_time_only_moves_on_sleep() {
        let sim = Sim::new(FlatRegs::new(64), BusAddr(0x1000));
        let r: Result<(), _> = sim.run(wait_for(
            &sim,
            Duration::from_millis(10),
            Duration::from_millis(1),
            || None,
        ));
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
            wait_for(
                &s2,
                Duration::from_millis(10),
                Duration::from_millis(1),
                || {
                    if s2.now() >= Instant::from_nanos(3_000_000) {
                        m.write32(0, 1);
                    }
                    (m.read32(0) == 1).then_some(())
                },
            )
            .await
        };
        assert!(sim.run(fut).is_ok());
        assert!(sim.now() >= Instant::from_nanos(3_000_000));
        assert!(sim.now() < Instant::from_nanos(5_000_000));
    }

    /// A free-running counter: reads the nanoseconds it was last ticked at.
    struct Counter {
        now: Instant,
        clocked: bool,
    }
    impl Device for Counter {
        fn mmio_read(&mut self, _: &mut Bus, _: usize, _: Width) -> u64 {
            self.now.as_nanos()
        }
        fn mmio_write(&mut self, _: &mut Bus, _: usize, _: Width, _: u64) {}
        fn tick(&mut self, _: &mut Bus, now: Instant) -> Option<Instant> {
            self.now = now;
            None
        }
        fn clocked(&self) -> bool {
            self.clocked
        }
    }

    #[test]
    fn clocked_models_see_the_current_time() {
        for clocked in [false, true] {
            let sim = Sim::new(
                Counter {
                    now: Instant::ZERO,
                    clocked,
                },
                BusAddr(0),
            );
            sim.advance(Duration::from_nanos(1234));
            let want = if clocked { 1234 } else { 0 };
            assert_eq!(sim.mmio().read32(0), want, "clocked = {clocked}");
        }
    }
}
