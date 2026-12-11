//! # hal-baremetal
//!
//! The caller's side of the `pure-hw` boundary, for an environment with
//! nothing underneath: a flat address space, memory-mapped device registers,
//! and DMA memory the CPU can address directly.
//!
//! This crate exists for two reasons. It is a working integration anyone
//! writing a kernel, unikernel or firmware can copy from, and it is the proof
//! that the `pure-hw` traits compile down to exactly the volatile load or
//! store a hand-written C driver would issue. Everything here is `unsafe` to
//! construct and safe to use; the safety argument is the caller's promise
//! that the addresses it hands over are mapped and belong to the device.
//!
//! A kernel with its own mapping and allocation machinery would implement
//! the same three traits over its own types; nothing in a driver changes.

#![no_std]
#![warn(missing_docs)]

use core::future::{Ready, ready};
use core::ptr;
use core::sync::atomic::{Ordering, fence};
use core::time::Duration;

use hw::hal::{Barrier, Clock, Diag, Sleep};
use hw::time::Deadline;
use hw::{BusAddr, DmaBuffer, Fence, Hal, Instant, Mmio};

pub mod probes;
#[cfg(target_arch = "x86_64")]
pub mod x86;
#[cfg(target_arch = "x86_64")]
pub use x86::X86PortIo;

/// A register region at a fixed virtual address.
///
/// Every access is a single volatile load or store of the requested width,
/// naturally aligned, with no reordering relative to other accesses on the
/// same region (volatile accesses are not reordered with each other by the
/// compiler; the hardware ordering of device memory is the platform's
/// concern, which is why drivers issue [`Fence`]s where it matters).
#[derive(Debug, Clone, Copy)]
pub struct VolatileMmio {
    base: *mut u8,
    len: usize,
}

impl VolatileMmio {
    /// A region of `len` bytes starting at `base`.
    ///
    /// # Safety
    ///
    /// `base..base + len` must be mapped as device memory for the lifetime
    /// of the returned value, must be at least 8-byte aligned, and must not
    /// be accessed through any other path while a driver owns this value.
    #[must_use]
    pub const unsafe fn new(base: *mut u8, len: usize) -> Self {
        Self { base, len }
    }

    /// Length in bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }
    /// Is the region empty?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline(always)]
    fn at<T>(&self, offset: usize) -> *mut T {
        debug_assert!(
            offset + size_of::<T>() <= self.len,
            "MMIO offset out of range"
        );
        debug_assert!(
            offset.is_multiple_of(size_of::<T>()),
            "misaligned MMIO access"
        );
        // Pointer arithmetic only; dereferenced in the volatile accessors.
        self.base.wrapping_add(offset).cast()
    }
}

macro_rules! volatile_access {
    ($($t:ty => $r:ident, $w:ident;)*) => {$(
        #[inline(always)]
        fn $r(&self, offset: usize) -> $t {
            // SAFETY: `new`'s contract guarantees the region is mapped for
            // our lifetime; `at` checks bounds and alignment in debug builds.
            unsafe { ptr::read_volatile(self.at::<$t>(offset)) }
        }
        #[inline(always)]
        fn $w(&self, offset: usize, value: $t) {
            // SAFETY: as above.
            unsafe { ptr::write_volatile(self.at::<$t>(offset), value) }
        }
    )*};
}

impl Mmio for VolatileMmio {
    volatile_access! {
        u8 => read8, write8;
        u16 => read16, write16;
        u32 => read32, write32;
        u64 => read64, write64;
    }
}

/// A coherent DMA buffer the CPU can address directly.
///
/// Suitable for identity-mapped or offset-mapped memory on cache-coherent
/// systems. The `sync_*` hooks are no-ops; a platform with non-coherent DMA
/// would wrap this and issue cache maintenance there.
#[derive(Debug)]
pub struct CoherentDma {
    ptr: *mut u8,
    len: usize,
    bus: BusAddr,
}

impl CoherentDma {
    /// Wrap `len` bytes at `ptr` whose device-visible address is `bus`.
    ///
    /// # Safety
    ///
    /// `ptr..ptr + len` must be valid, writable, and exclusively owned by
    /// this value for its lifetime, except for writes performed by the
    /// device at `bus`. It must stay mapped and must not be moved.
    #[must_use]
    pub const unsafe fn new(ptr: *mut u8, len: usize, bus: BusAddr) -> Self {
        Self { ptr, len, bus }
    }

    #[inline(always)]
    fn at<T>(&self, offset: usize) -> *mut T {
        debug_assert!(
            offset + size_of::<T>() <= self.len,
            "DMA offset out of range"
        );
        self.ptr.wrapping_add(offset).cast()
    }
}

macro_rules! dma_typed {
    ($($t:ty => $r:ident, $w:ident;)*) => {$(
        #[inline(always)]
        fn $r(&self, offset: usize) -> $t {
            // SAFETY: `new`'s contract; `at` checks bounds in debug builds.
            // Unaligned because descriptor fields are only guaranteed to be
            // packed, and the device writes concurrently so this is volatile.
            <$t>::from_le(unsafe { ptr::read_volatile(self.at::<$t>(offset)) })
        }
        #[inline(always)]
        fn $w(&mut self, offset: usize, v: $t) {
            // SAFETY: as above.
            unsafe { ptr::write_volatile(self.at::<$t>(offset), v.to_le()) }
        }
    )*};
}

impl DmaBuffer for CoherentDma {
    #[inline(always)]
    fn bus_addr(&self) -> BusAddr {
        self.bus
    }
    #[inline(always)]
    fn len(&self) -> usize {
        self.len
    }
    #[inline]
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        assert!(offset + dst.len() <= self.len, "DMA read out of range");
        for (i, b) in dst.iter_mut().enumerate() {
            // SAFETY: bounds asserted above; `new`'s contract covers validity.
            *b = unsafe { ptr::read_volatile(self.at::<u8>(offset + i)) };
        }
    }
    #[inline]
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        assert!(offset + src.len() <= self.len, "DMA write out of range");
        for (i, b) in src.iter().enumerate() {
            // SAFETY: as above.
            unsafe { ptr::write_volatile(self.at::<u8>(offset + i), *b) };
        }
    }
    dma_typed! {
        u16 => read_u16_le, write_u16_le;
        u32 => read_u32_le, write_u32_le;
        u64 => read_u64_le, write_u64_le;
    }
}

// SAFETY: a `VolatileMmio` is an address and a length. Moving it to another
// thread moves the right to issue volatile accesses to device registers,
// which the hardware arbitrates itself: register semantics under concurrent
// access are the device's, exactly as for a C driver touching the same BAR
// from two CPUs. `new`'s contract (mapped for the value's lifetime, no other
// access path) does not depend on which thread holds it.
unsafe impl Send for VolatileMmio {}
// SAFETY: every method takes `&self` and performs one volatile access; two
// threads accessing the same register region through shared references is
// what the `Mmio` contract already describes (the caller orders accesses
// where the device needs it, as above).
unsafe impl Sync for VolatileMmio {}

// SAFETY: a `CoherentDma` exclusively owns its memory (`new`'s contract), so
// moving it to another thread moves that ownership; the device's concurrent
// writes are the same on every thread of a cache-coherent system.
unsafe impl Send for CoherentDma {}
// SAFETY: shared references only read (`read_*` are volatile loads of memory
// this value owns); writes need `&mut self`. Partitioning a DMA region
// between threads is the caller's job, as it is for the device.
unsafe impl Sync for CoherentDma {}

/// Map a driver's [`Fence`] the way Linux maps it on a generic
/// architecture: `dma_wmb` is a release fence, `dma_rmb` an acquire fence,
/// `mb` a full fence. On x86 the first two are compiler-only barriers, as
/// they should be.
#[inline(always)]
fn issue(f: Fence) {
    match f {
        Fence::DmaWrite => fence(Ordering::Release),
        Fence::DmaRead => fence(Ordering::Acquire),
        Fence::Full => fence(Ordering::SeqCst),
    }
}

/// A [`Hal`] for an environment with a monotonic counter and nothing else.
///
/// `now` is a caller-supplied function returning nanoseconds (for example a
/// scaled TSC or a system timer). `sleep` busy-waits on that counter and
/// resolves immediately, so control paths driven with
/// [`hw::hal::block_on`] simply block, which is what a boot-time
/// environment wants. Logs and events are discarded (the defaults of
/// [`Diag`]); wrap it to add a sink.
#[derive(Debug, Clone, Copy)]
pub struct BusyWaitHal<C> {
    clock: C,
}

impl<C: Fn() -> u64> BusyWaitHal<C> {
    /// Use `clock` (nanoseconds, monotonic) as the time source.
    pub const fn new(clock: C) -> Self {
        Self { clock }
    }
}

impl<C: Fn() -> u64> Clock for BusyWaitHal<C> {
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::from_nanos((self.clock)())
    }
}

impl<C: Fn() -> u64> Sleep for BusyWaitHal<C> {
    type Delay<'a>
        = Ready<()>
    where
        Self: 'a;

    #[inline]
    fn sleep(&self, d: Duration) -> Ready<()> {
        let deadline = self.now() + d;
        while self.now() < deadline {
            core::hint::spin_loop();
        }
        ready(())
    }
}

impl<C: Fn() -> u64> Barrier for BusyWaitHal<C> {
    #[inline(always)]
    fn fence(&self, f: Fence) {
        issue(f);
    }
}

impl<C: Fn() -> u64> Diag for BusyWaitHal<C> {}

impl<C: Fn() -> u64> Hal for BusyWaitHal<C> {
    type Mmio = VolatileMmio;
    type Dma = CoherentDma;
}

/// A [`Hal`] whose `sleep` never blocks: it returns a
/// [`Deadline`] that is `Pending` until the counter passes it.
///
/// For a boot loop that brings several devices up at once with no
/// executor: pin each control future, wrap it in [`hw::exec::Task`], and
/// poll them round-robin between other work. A driver that sleeps yields
/// its turn instead of spinning the CPU for everyone.
///
/// ```ignore
/// let hal = PollingHal::new(clock::now_ns);
/// let a = pin!(nvme.enable(&hal));
/// let b = pin!(ahci.reset(&hal));
/// let (mut a, mut b) = (Task::new(a), Task::new(b));
/// while !(a.poll() & b.poll()) {
///     other_boot_work();
/// }
/// ```
#[derive(Debug, Clone, Copy)]
pub struct PollingHal<C> {
    clock: C,
}

impl<C: Fn() -> u64> PollingHal<C> {
    /// Use `clock` (nanoseconds, monotonic) as the time source.
    pub const fn new(clock: C) -> Self {
        Self { clock }
    }
}

impl<C: Fn() -> u64> Clock for PollingHal<C> {
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::from_nanos((self.clock)())
    }
}

impl<C: Fn() -> u64> Sleep for PollingHal<C> {
    type Delay<'a>
        = Deadline<'a, Self>
    where
        Self: 'a;

    #[inline]
    fn sleep(&self, d: Duration) -> Deadline<'_, Self> {
        Deadline::after(self, d)
    }
}

impl<C: Fn() -> u64> Barrier for PollingHal<C> {
    #[inline(always)]
    fn fence(&self, f: Fence) {
        issue(f);
    }
}

impl<C: Fn() -> u64> Diag for PollingHal<C> {}

impl<C: Fn() -> u64> Hal for PollingHal<C> {
    type Mmio = VolatileMmio;
    type Dma = CoherentDma;
}
