//! Fault injection at the effect boundary: works against any device, a
//! model or real silicon in a lab, with no per-device code.
//!
//! * [`Faulty`] wraps a register block (`Mmio` or `PortIo`) and applies a
//!   [`Plan`]: [`GoneAfter`] (surprise removal), [`Stuck`] bits,
//!   [`DropWrites`], a [`Flip`]ped bit. Plans compose as tuples:
//!   `(GoneAfter { accesses: 40 }, Stuck { .. })`.
//! * [`FaultyHal`] wraps an environment: a forward clock jump after so
//!   many reads of the clock, and sleeps that return at once.
//!
//! A device model's own `inject(..)` stays for faults only the device can
//! express (a bad completion, a malformed descriptor).
//!
//! ```
//! use hw::{ArrayMmio, Mmio};
//! use probe::fault::{Faulty, GoneAfter, Stuck};
//!
//! let regs = ArrayMmio::<16>::new();
//! let m = Faulty::new(&regs, (GoneAfter { accesses: 3 }, Stuck { offset: 0x4, mask: 0x1, value: 0x1 }));
//! m.write32(0x4, 0);
//! assert_eq!(m.read32(0x4), 1); // bit 0 stuck at 1
//! assert_eq!(m.read16(0x6), 0); // the upper half is not stuck
//! assert_eq!(m.read32(0x0), 0xffff_ffff); // fourth access: the device is gone
//! ```

use core::cell::Cell;
use core::time::Duration;

use hw::event::Event;
use hw::hal::{Barrier, Clock, Diag, Sleep};
use hw::regmap::Width;
use hw::{Fence, Instant, Level, Mmio, PortIo};

use crate::record::width_mask;

/// What a [`Faulty`] does to each access. `n` counts the accesses (reads
/// and writes) made through the wrapper before this one.
pub trait Plan {
    /// The value a read returns; `device` performs the real read (a plan
    /// that does not call it leaves the device untouched).
    #[inline]
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        let _ = (n, offset, width);
        device()
    }
    /// The value to write, or `None` to drop the write.
    #[inline]
    fn write(&self, n: u64, offset: usize, width: Width, value: u64) -> Option<u64> {
        let _ = (n, offset, width);
        Some(value)
    }
}

/// No faults.
impl Plan for () {}

impl<A: Plan, B: Plan> Plan for (A, B) {
    #[inline]
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        self.0
            .read(n, offset, width, || self.1.read(n, offset, width, device))
    }
    #[inline]
    fn write(&self, n: u64, offset: usize, width: Width, value: u64) -> Option<u64> {
        self.0
            .write(n, offset, width, value)
            .and_then(|v| self.1.write(n, offset, width, v))
    }
}

impl<A: Plan, B: Plan, C: Plan> Plan for (A, B, C) {
    #[inline]
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        (&self.0, (&self.1, &self.2)).read(n, offset, width, device)
    }
    #[inline]
    fn write(&self, n: u64, offset: usize, width: Width, value: u64) -> Option<u64> {
        (&self.0, (&self.1, &self.2)).write(n, offset, width, value)
    }
}

impl<P: Plan + ?Sized> Plan for &P {
    #[inline]
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        (**self).read(n, offset, width, device)
    }
    #[inline]
    fn write(&self, n: u64, offset: usize, width: Width, value: u64) -> Option<u64> {
        (**self).write(n, offset, width, value)
    }
}

/// After `accesses` accesses the device is gone: reads return all ones
/// without touching it and writes go nowhere (surprise removal).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GoneAfter {
    /// Accesses that still reach the device.
    pub accesses: u64,
}

impl Plan for GoneAfter {
    #[inline]
    fn read(&self, n: u64, _: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        if n >= self.accesses {
            width_mask(width)
        } else {
            device()
        }
    }
    #[inline]
    fn write(&self, n: u64, _: usize, _: Width, value: u64) -> Option<u64> {
        (n < self.accesses).then_some(value)
    }
}

/// Surprise removal counted across every wrapper that shares it: after
/// `at` accesses through any of them, reads return all ones and writes go
/// nowhere. It also counts the reads the vanished device answered, so a
/// test can tell a run that never needed the device again (and may
/// succeed) from one that read all ones and must fail `Gone`.
///
/// One device often has several register blocks (a PCI function's
/// configuration space and its MSI-X table, a BAR and its doorbells);
/// wrap each in `Faulty::new(block, &removal)` and they leave the bus
/// together.
///
/// ```
/// use hw::{ArrayMmio, Mmio};
/// use probe::fault::{Faulty, Removal};
///
/// let (bar, table) = (ArrayMmio::<4>::new(), ArrayMmio::<4>::new());
/// let gone = Removal::after(2);
/// let (bar, table) = (Faulty::new(&bar, &gone), Faulty::new(&table, &gone));
/// bar.write32(0, 1);
/// assert_eq!(table.read32(0), 0);                // second access: still there
/// assert_eq!(bar.read32(0), u32::MAX);           // third: gone, for both
/// assert_eq!(table.read32(0), u32::MAX);
/// assert_eq!((gone.accesses(), gone.lost_reads()), (4, 2));
/// ```
#[derive(Debug)]
pub struct Removal {
    at: u64,
    n: Cell<u64>,
    lost_reads: Cell<u64>,
}

impl Removal {
    /// Gone after `at` accesses (`u64::MAX`: never).
    #[must_use]
    pub const fn after(at: u64) -> Self {
        Self {
            at,
            n: Cell::new(0),
            lost_reads: Cell::new(0),
        }
    }
    /// Accesses made through every wrapper so far (a clean run's count is
    /// the sweep's upper bound).
    pub fn accesses(&self) -> u64 {
        self.n.get()
    }
    /// Reads answered with all ones because the device was gone.
    pub fn lost_reads(&self) -> u64 {
        self.lost_reads.get()
    }
    /// Is the device gone from the next access on?
    pub fn is_gone(&self) -> bool {
        self.n.get() >= self.at
    }
    #[inline]
    fn tick(&self) -> bool {
        let gone = self.is_gone();
        self.n.set(self.n.get() + 1);
        gone
    }
}

/// Counts on its own shared counter; the wrapper's per-block `n` is
/// ignored.
impl Plan for Removal {
    #[inline]
    fn read(&self, _: u64, _: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.tick() {
            self.lost_reads.set(self.lost_reads.get() + 1);
            width_mask(width)
        } else {
            device()
        }
    }
    #[inline]
    fn write(&self, _: u64, _: usize, _: Width, value: u64) -> Option<u64> {
        (!self.tick()).then_some(value)
    }
}

/// The bits `mask` of the (up to 64-bit, little-endian) register at
/// `offset` read as `value`, whatever the device says, for any access
/// width or alignment that overlaps them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stuck {
    /// The register's offset.
    pub offset: usize,
    /// Which bits are stuck.
    pub mask: u64,
    /// What they read as.
    pub value: u64,
}

impl Plan for Stuck {
    #[inline]
    fn read(&self, _: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        let m = place(offset, width, self.offset, self.mask);
        let v = place(offset, width, self.offset, self.value);
        (device() & !m) | (v & m)
    }
}

/// Writes that start at `offset` are dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DropWrites {
    /// The register.
    pub offset: usize,
}

impl Plan for DropWrites {
    #[inline]
    fn write(&self, _: u64, offset: usize, _: Width, value: u64) -> Option<u64> {
        (offset != self.offset).then_some(value)
    }
}

/// From access number `after` on, bit `bit` (0..64) of the register at
/// `offset` reads inverted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flip {
    /// The register's offset.
    pub offset: usize,
    /// The bit, counted from bit 0 of the byte at `offset`.
    pub bit: u32,
    /// Accesses before the flip starts.
    pub after: u64,
}

impl Plan for Flip {
    #[inline]
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        let v = device();
        if n >= self.after && self.bit < 64 {
            v ^ place(offset, width, self.offset, 1 << self.bit)
        } else {
            v
        }
    }
}

/// `x`, the value of a 64-bit little-endian register at `reg`, as seen by
/// an access of `width` at `at`: the overlapping bytes moved into place,
/// the rest zero.
#[must_use]
pub const fn place(at: usize, width: Width, reg: usize, x: u64) -> u64 {
    let moved = if reg >= at {
        let d = reg - at;
        if d >= 8 { 0 } else { x << (d * 8) }
    } else {
        let d = at - reg;
        if d >= 8 { 0 } else { x >> (d * 8) }
    };
    moved & width_mask(width)
}

/// A register block whose accesses go through a [`Plan`].
pub struct Faulty<M, P> {
    inner: M,
    plan: P,
    accesses: Cell<u64>,
}

impl<M, P> Faulty<M, P> {
    /// Wrap `inner` with `plan`.
    pub const fn new(inner: M, plan: P) -> Self {
        Self {
            inner,
            plan,
            accesses: Cell::new(0),
        }
    }
    /// Accesses made so far.
    pub fn accesses(&self) -> u64 {
        self.accesses.get()
    }
    /// The wrapped block.
    pub const fn inner(&self) -> &M {
        &self.inner
    }
    /// The plan.
    pub const fn plan(&self) -> &P {
        &self.plan
    }
    #[inline]
    fn tick(&self) -> u64 {
        let n = self.accesses.get();
        self.accesses.set(n + 1);
        n
    }
}

macro_rules! faulty_mmio {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, offset: usize) -> $t {
            let n = self.tick();
            self.plan.read(n, offset, Width::$width, || self.inner.$r(offset) as u64) as $t
        }
        #[inline]
        fn $w(&self, offset: usize, value: $t) {
            let n = self.tick();
            if let Some(v) = self.plan.write(n, offset, Width::$width, value as u64) {
                self.inner.$w(offset, v as $t);
            }
        }
    )*};
}

impl<M: Mmio, P: Plan> Mmio for Faulty<M, P> {
    faulty_mmio! {
        read8 write8 u8, W8;
        read16 write16 u16, W16;
        read32 write32 u32, W32;
        read64 write64 u64, W64;
    }
}

macro_rules! faulty_port {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, port: u16) -> $t {
            let n = self.tick();
            self.plan.read(n, port as usize, Width::$width, || self.inner.$r(port) as u64) as $t
        }
        #[inline]
        fn $w(&self, port: u16, value: $t) {
            let n = self.tick();
            if let Some(v) = self.plan.write(n, port as usize, Width::$width, value as u64) {
                self.inner.$w(port, v as $t);
            }
        }
    )*};
}

impl<M: PortIo, P: Plan> PortIo for Faulty<M, P> {
    faulty_port! {
        inb outb u8, W8;
        inw outw u16, W16;
        inl outl u32, W32;
    }
}

macro_rules! faulty_config {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, offset: u16) -> $t {
            let f = &self.0;
            let n = f.tick();
            f.plan.read(n, usize::from(offset), Width::$width, || f.inner.$r(offset) as u64) as $t
        }
        #[inline]
        fn $w(&self, offset: u16, value: $t) {
            let f = &self.0;
            let n = f.tick();
            if let Some(v) = f.plan.write(n, usize::from(offset), Width::$width, value as u64) {
                f.inner.$w(offset, v as $t);
            }
        }
    )*};
}

/// Configuration space under a plan: a removed function reads all ones
/// (Linux `PCI_POSSIBLE_ERROR`), a stuck status bit, a dropped command
/// write. Every width is forwarded as itself.
///
/// A separate type from [`Faulty`] so a method call on it never has to
/// choose between `Mmio::read32` and `PciConfig::read32`; it counts and
/// plans exactly like one (a [`Removal`] shared with the function's BAR
/// wrappers takes both off the bus together).
///
/// ```
/// use hw::PciConfig;
/// use hw::testing::ZeroConfig;
/// use probe::fault::{FaultyConfig, GoneAfter};
///
/// let cfg = FaultyConfig::new(ZeroConfig, GoneAfter { accesses: 1 });
/// assert_eq!(cfg.read16(0x00), 0);
/// assert_eq!(cfg.read16(0x00), 0xffff);   // the vendor id of a function that left
/// assert_eq!(cfg.accesses(), 2);
/// ```
pub struct FaultyConfig<C, P>(Faulty<C, P>);

impl<C, P> FaultyConfig<C, P> {
    /// Wrap `inner` with `plan`.
    pub const fn new(inner: C, plan: P) -> Self {
        Self(Faulty::new(inner, plan))
    }
    /// Accesses made so far.
    pub fn accesses(&self) -> u64 {
        self.0.accesses()
    }
    /// The wrapped configuration space.
    pub const fn inner(&self) -> &C {
        self.0.inner()
    }
    /// The plan.
    pub const fn plan(&self) -> &P {
        self.0.plan()
    }
}

impl<C: hw::PciConfig, P: Plan> hw::PciConfig for FaultyConfig<C, P> {
    faulty_config! {
        read8 write8 u8, W8;
        read16 write16 u16, W16;
        read32 write32 u32, W32;
    }
}

/// An environment whose clock can jump forward and whose sleeps can
/// return at once: the two ways a real kernel's time misbehaves that a
/// driver's waits must survive (they measure bounds on `now`, never by
/// counting sleeps).
///
/// ```
/// use core::time::Duration;
/// use hw::{Clock, NopHal, ArrayMmio, dma::HostDma};
/// use probe::fault::FaultyHal;
///
/// let base = NopHal::new();
/// let hal = FaultyHal::new(base).jump(2, Duration::from_secs(1));
/// assert_eq!(hal.now().as_nanos(), 0);
/// assert_eq!(hal.now().as_nanos(), 0);
/// assert_eq!(hal.now().as_nanos(), 1_000_000_000); // third read: jumped
/// ```
pub struct FaultyHal<H> {
    inner: H,
    jump: Option<(u64, Duration)>,
    early_every: u32,
    nows: Cell<u64>,
    sleeps: Cell<u32>,
}

impl<H> FaultyHal<H> {
    /// Wrap `inner` with no faults.
    pub const fn new(inner: H) -> Self {
        Self {
            inner,
            jump: None,
            early_every: 0,
            nows: Cell::new(0),
            sleeps: Cell::new(0),
        }
    }
    /// After `reads` reads of the clock, every later reading is `by`
    /// later than the wrapped clock (a one-time forward jump: time stays
    /// monotonic).
    pub fn jump(self, reads: u64, by: Duration) -> Self {
        Self {
            jump: Some((reads, by)),
            ..self
        }
    }
    /// Every `every`th sleep (1 = every sleep) returns as soon as polled,
    /// as an interrupt or a spurious wakeup would make it. With `every = 1`
    /// a simulator whose time moves only on sleep never advances, so a
    /// wait that needs time to pass never ends: use 2 or more there.
    pub fn early_sleeps(self, every: u32) -> Self {
        Self {
            early_every: every,
            ..self
        }
    }
    /// The wrapped environment.
    pub const fn inner(&self) -> &H {
        &self.inner
    }
}

impl<H: Clock> Clock for FaultyHal<H> {
    #[inline]
    fn now(&self) -> Instant {
        let n = self.nows.get();
        self.nows.set(n + 1);
        let t = self.inner.now();
        match self.jump {
            Some((after, by)) if n >= after => t.saturating_add(by),
            _ => t,
        }
    }
}

impl<H: Sleep> Sleep for FaultyHal<H> {
    type Delay<'a>
        = H::Delay<'a>
    where
        Self: 'a;
    #[inline]
    fn sleep(&self, d: Duration) -> Self::Delay<'_> {
        let k = self.sleeps.get().wrapping_add(1);
        self.sleeps.set(k);
        if self.early_every != 0 && k.is_multiple_of(self.early_every) {
            self.inner.sleep(Duration::ZERO)
        } else {
            self.inner.sleep(d)
        }
    }
}

impl<H: Barrier> Barrier for FaultyHal<H> {
    #[inline]
    fn fence(&self, fence: Fence) {
        self.inner.fence(fence);
    }
}

impl<H: Diag> Diag for FaultyHal<H> {
    #[inline]
    fn log(&self, level: Level, device: &'static str, args: core::fmt::Arguments<'_>) {
        self.inner.log(level, device, args);
    }
    #[inline]
    fn log_enabled(&self, level: Level) -> bool {
        self.inner.log_enabled(level)
    }
    #[inline]
    fn events_enabled(&self) -> bool {
        self.inner.events_enabled()
    }
    #[inline]
    fn event(&self, event: &Event<'_>) {
        self.inner.event(event);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use proptest::prelude::*;

    fn width(i: u8) -> Width {
        [Width::W8, Width::W16, Width::W32, Width::W64][i as usize % 4]
    }

    proptest! {
        /// `place` agrees with a byte-array model of the register and the access.
        #[test]
        fn place_matches_bytes(at in 0usize..24, w in 0u8..4, reg in 0usize..24, x: u64) {
            let w = width(w);
            let mut mem = [0u8; 48];
            mem[reg..reg + 8].copy_from_slice(&x.to_le_bytes());
            let mut b = [0u8; 8];
            b[..w.bytes()].copy_from_slice(&mem[at..at + w.bytes()]);
            prop_assert_eq!(place(at, w, reg, x), u64::from_le_bytes(b));
        }

        /// Stuck bits read as stuck through every width; other bits pass.
        #[test]
        fn stuck_overrides_only_its_bits(init: u32, mask: u32, value: u32, off in 0usize..4) {
            let regs = ArrayMmio::<4>::new();
            regs.write32(4, init);
            let m = Faulty::new(&regs, Stuck { offset: 4, mask: mask.into(), value: value.into() });
            let want = (init & !mask) | (value & mask);
            prop_assert_eq!(m.read32(4), want);
            prop_assert_eq!(m.read8(4 + off), (want >> (off * 8)) as u8);
        }

        /// GoneAfter: exactly `k` accesses reach the device.
        #[test]
        fn gone_after_k(k in 0u64..8, writes in 0u64..8) {
            let regs = ArrayMmio::<4>::new();
            let m = Faulty::new(&regs, GoneAfter { accesses: k });
            for i in 0..writes {
                m.write32(0, i as u32 + 1);
            }
            let reached = writes.min(k);
            prop_assert_eq!(regs.word(0), reached as u32);
            let r = m.read16(0);
            if writes >= k {
                prop_assert_eq!(r, 0xffff);
            } else {
                prop_assert_eq!(u64::from(r), reached);
            }
        }

        /// Flip inverts its bit from access `after` on, for any access width.
        #[test]
        fn flip_from_after(bit in 0u32..32, after in 0u64..4, w in 0u8..3) {
            let regs = ArrayMmio::<4>::new();
            let m = Faulty::new(&regs, Flip { offset: 0, bit, after });
            let w = width(w);
            for n in 0..6u64 {
                let v = match w {
                    Width::W8 => u64::from(m.read8(0)),
                    Width::W16 => u64::from(m.read16(0)),
                    _ => u64::from(m.read32(0)),
                };
                let visible = (bit as usize) < w.bytes() * 8;
                let want = if n >= after && visible { 1u64 << bit } else { 0 };
                prop_assert_eq!(v, want);
            }
        }
    }

    #[test]
    fn drop_writes_and_ports() {
        let regs = ArrayMmio::<4>::new();
        let m = Faulty::new(&regs, DropWrites { offset: 8 });
        m.write32(8, 5);
        m.write32(4, 6);
        assert_eq!((regs.word(8), regs.word(4)), (0, 6));
        assert_eq!(m.accesses(), 2);
    }

    #[test]
    fn early_sleeps_and_monotonic_jump() {
        use hw::NopHal;
        let hal = FaultyHal::new(NopHal::new())
            .early_sleeps(2)
            .jump(0, Duration::from_millis(5));
        let mut last = Instant::ZERO;
        for _ in 0..4 {
            hw::hal::block_on(hal.sleep(Duration::from_millis(1)), || {});
            let t = hal.now();
            assert!(t >= last);
            last = t;
        }
        assert_eq!(last.as_nanos(), 5_000_000);
    }
}
