//! Memory shared between the driver and the device.
//!
//! Descriptor rings, queues, scatter lists and command blocks live in memory
//! the device reads and writes over the bus. Allocating it, mapping it and
//! knowing its bus address are all impure, so the caller does them and hands
//! the driver a [`DmaBuffer`]. For payloads the caller can supply a mapped
//! [`BusAddr`] or transfer ownership of an allocation. [`memory::Memory`]
//! supports both ordinary and device-only allocations.
//!
//! Accesses go through narrow typed methods so that the caller's
//! implementation can use volatile loads and stores; the driver cannot, and
//! must not, hold a plain slice into device-shared memory.
//!
//! Byte order: devices in this workspace define their structures in
//! little-endian, so the `_le` accessors are the common case. The driver
//! never sees the host's endianness.

// Keep accesses at the width chosen by the device driver, including
// through nested subranges and translated bus-address views. Compute
// the parent offset before borrowing a mutable backing implementation.
macro_rules! forward_io {
    (@word $this:ident, $buffer:expr, $index:expr, $read:ident, $write:ident, $ty:ty) => {
        #[inline(always)]
        fn $read(&$this, i: usize) -> $ty {
            ($buffer).$read(($index)(i, size_of::<$ty>()))
        }
        #[inline(always)]
        fn $write(&mut $this, i: usize, value: $ty) {
            let off = ($index)(i, size_of::<$ty>());
            ($buffer).$write(off, value);
        }
    };
    ($this:ident, $buffer:expr, $index:expr) => {
        #[inline(always)]
        fn read_bytes(&$this, i: usize, dst: &mut [u8]) {
            ($buffer).read_bytes(($index)(i, dst.len()), dst);
        }
        #[inline(always)]
        fn write_bytes(&mut $this, i: usize, src: &[u8]) {
            let off = ($index)(i, src.len());
            ($buffer).write_bytes(off, src);
        }
        #[inline(always)]
        fn zero(&mut $this, i: usize, n: usize) {
            let off = ($index)(i, n);
            ($buffer).zero(off, n);
        }
        #[inline(always)]
        fn sync_for_device(&$this, i: usize, n: usize) {
            ($buffer).sync_for_device(($index)(i, n), n);
        }
        #[inline(always)]
        fn sync_for_cpu(&$this, i: usize, n: usize) {
            ($buffer).sync_for_cpu(($index)(i, n), n);
        }
        forward_io!(@word $this, $buffer, $index, read_u8, write_u8, u8);
        forward_io!(@word $this, $buffer, $index, read_u16_le, write_u16_le, u16);
        forward_io!(@word $this, $buffer, $index, read_u32_le, write_u32_le, u32);
        forward_io!(@word $this, $buffer, $index, read_u64_le, write_u64_le, u64);
    };
}
pub mod memory;
mod remap;
mod view;
pub use remap::Remap;
pub use view::View;

/// An address as seen by the device on its bus.
///
/// Distinct from any CPU pointer. The caller produces these when it maps
/// memory; the driver only ever stores and compares them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[repr(transparent)]
pub struct BusAddr(pub u64);

impl BusAddr {
    /// The address `off` bytes further on.
    #[inline(always)]
    #[must_use]
    pub const fn offset(self, off: u64) -> Self {
        Self(self.0 + off)
    }
    /// Is this address a multiple of `align` (a power of two)?
    #[inline(always)]
    #[must_use]
    pub const fn is_aligned(self, align: u64) -> bool {
        debug_assert!(align.is_power_of_two());
        self.0 & (align - 1) == 0
    }
}

impl core::fmt::LowerHex for BusAddr {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::LowerHex::fmt(&self.0, f)
    }
}

/// One physically contiguous piece of a payload: a bus address and a byte
/// count (Linux `struct scatterlist` element, whose length is an
/// `unsigned int`).
///
/// This is how a caller describes a transfer to every driver here: a PRP or
/// SGL entry (NVMe), a PRDT entry (AHCI), a Tx descriptor (e1000e) each
/// come from one `Segment`. The driver never sees the bytes behind it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Segment {
    /// Bus address of the first byte.
    pub addr: BusAddr,
    /// Length in bytes.
    pub len: u32,
}

impl Segment {
    /// A segment of `len` bytes at `addr`.
    #[inline(always)]
    #[must_use]
    pub const fn new(addr: BusAddr, len: u32) -> Self {
        Self { addr, len }
    }
    /// Bus address one past the last byte.
    #[inline(always)]
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.addr.0 + self.len as u64
    }
    /// Is the segment empty?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// A region of memory the device can access, owned by the caller.
///
/// Reads take `&self` because the device may be writing concurrently and the
/// implementation must not assume otherwise. Writes take `&mut self` so that
/// the type system records that exactly one CPU-side owner mutates a region.
///
/// Implementors provide the byte-slice primitives; the typed accessors have
/// defaults that must inline to plain loads and stores. Implementors on
/// targets where that matters should override the typed accessors with
/// volatile ones.
pub trait DmaBuffer {
    /// Bus address of byte 0.
    fn bus_addr(&self) -> BusAddr;
    /// Length in bytes.
    fn len(&self) -> usize;

    /// Copy `dst.len()` bytes starting at `offset` into `dst`.
    fn read_bytes(&self, offset: usize, dst: &mut [u8]);
    /// Copy `src` into the buffer starting at `offset`.
    fn write_bytes(&mut self, offset: usize, src: &[u8]);

    /// Make CPU writes in `offset..offset + len` visible to the device.
    ///
    /// A no-op on cache-coherent systems. Drivers call this before ringing a
    /// doorbell that tells the device to read what they wrote.
    #[inline(always)]
    fn sync_for_device(&self, offset: usize, len: usize) {
        let _ = (offset, len);
    }
    /// Make device writes in `offset..offset + len` visible to the CPU.
    ///
    /// A no-op on cache-coherent systems. Drivers call this before reading
    /// something the device may have written.
    #[inline(always)]
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        let _ = (offset, len);
    }

    /// Is the buffer empty?
    #[inline(always)]
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Bus address of byte `offset`.
    #[inline(always)]
    fn bus_addr_at(&self, offset: usize) -> BusAddr {
        debug_assert!(offset <= self.len());
        self.bus_addr().offset(offset as u64)
    }

    /// Read the byte at `offset`.
    #[inline(always)]
    fn read_u8(&self, offset: usize) -> u8 {
        let mut b = [0; 1];
        self.read_bytes(offset, &mut b);
        b[0]
    }
    /// Read a little-endian `u16` at `offset`.
    #[inline(always)]
    fn read_u16_le(&self, offset: usize) -> u16 {
        let mut b = [0; 2];
        self.read_bytes(offset, &mut b);
        u16::from_le_bytes(b)
    }
    /// Read a little-endian `u32` at `offset`.
    #[inline(always)]
    fn read_u32_le(&self, offset: usize) -> u32 {
        let mut b = [0; 4];
        self.read_bytes(offset, &mut b);
        u32::from_le_bytes(b)
    }
    /// Read a little-endian `u64` at `offset`.
    #[inline(always)]
    fn read_u64_le(&self, offset: usize) -> u64 {
        let mut b = [0; 8];
        self.read_bytes(offset, &mut b);
        u64::from_le_bytes(b)
    }
    /// Write the byte at `offset`.
    #[inline(always)]
    fn write_u8(&mut self, offset: usize, v: u8) {
        self.write_bytes(offset, &[v]);
    }
    /// Write a little-endian `u16` at `offset`.
    #[inline(always)]
    fn write_u16_le(&mut self, offset: usize, v: u16) {
        self.write_bytes(offset, &v.to_le_bytes());
    }
    /// Write a little-endian `u32` at `offset`.
    #[inline(always)]
    fn write_u32_le(&mut self, offset: usize, v: u32) {
        self.write_bytes(offset, &v.to_le_bytes());
    }
    /// Write a little-endian `u64` at `offset`.
    #[inline(always)]
    fn write_u64_le(&mut self, offset: usize, v: u64) {
        self.write_bytes(offset, &v.to_le_bytes());
    }
    /// Zero `len` bytes at `offset`.
    #[inline]
    fn zero(&mut self, offset: usize, len: usize) {
        const Z: [u8; 64] = [0; 64];
        let mut done = 0;
        while done < len {
            let n = (len - done).min(Z.len());
            self.write_bytes(offset + done, &Z[..n]);
            done += n;
        }
    }
}

impl<D: DmaBuffer + ?Sized> DmaBuffer for &mut D {
    #[inline(always)]
    fn bus_addr(&self) -> BusAddr {
        (**self).bus_addr()
    }
    #[inline(always)]
    fn bus_addr_at(&self, offset: usize) -> BusAddr {
        (**self).bus_addr_at(offset)
    }
    #[inline(always)]
    fn len(&self) -> usize {
        (**self).len()
    }
    forward_io!(self, **self, |i, _| i);
}

/// A plain byte array as a [`DmaBuffer`], for tests, models and hosts where
/// ordinary memory is device-visible (simulators, wasm).
///
/// `bus` is whatever bus address the caller wants the device model to see.
#[derive(Debug, Clone)]
pub struct HostDma<B> {
    bytes: B,
    bus: BusAddr,
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> HostDma<B> {
    /// Wrap `bytes`, reporting `bus` as its bus address.
    pub const fn new(bytes: B, bus: BusAddr) -> Self {
        Self { bytes, bus }
    }
    /// Borrow the backing bytes.
    pub fn bytes(&self) -> &[u8] {
        self.bytes.as_ref()
    }
    /// Mutably borrow the backing bytes (for a device model to write into).
    pub fn bytes_mut(&mut self) -> &mut [u8] {
        self.bytes.as_mut()
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> DmaBuffer for HostDma<B> {
    #[inline(always)]
    fn bus_addr(&self) -> BusAddr {
        self.bus
    }
    #[inline(always)]
    fn len(&self) -> usize {
        self.bytes.as_ref().len()
    }
    #[inline(always)]
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        dst.copy_from_slice(&self.bytes.as_ref()[offset..offset + dst.len()]);
    }
    #[inline(always)]
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.bytes.as_mut()[offset..offset + src.len()].copy_from_slice(src);
    }
}
