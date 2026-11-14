//! Memory-mapped register access.
//!
//! [`Mmio`] is the caller's view of one contiguous register region (a PCI
//! BAR, a chunk of an SoC's address space, a simulated device). The driver
//! never knows where it lives or how it is mapped. [`Window`] carves a
//! sub-region out of one at a fixed offset, so a driver can hand its
//! "operational registers" to a sub-component without exposing the whole
//! BAR. [`Reg`] is a typed offset so that register names appear once.
//!
//! Offsets are byte offsets from the start of the region. Accesses are
//! naturally aligned to their width; a caller may debug-assert this.
//!
//! All methods take `&self`: the hardware behind a register changes on its
//! own and may be touched from several contexts, so exclusive access can only
//! be a caller-level decision.

/// A register region. Implemented by the caller.
///
/// Every method must compile to the single volatile access of the right
/// width in the caller's implementation; drivers rely on reads and writes
/// not being merged, split or reordered relative to each other on the same
/// region.
pub trait Mmio {
    /// Read a 32-bit register at `offset`.
    fn read32(&self, offset: usize) -> u32;
    /// Write a 32-bit register at `offset`.
    fn write32(&self, offset: usize, value: u32);

    /// Read a 16-bit register.
    fn read16(&self, offset: usize) -> u16;
    /// Write a 16-bit register.
    fn write16(&self, offset: usize, value: u16);

    /// Read an 8-bit register.
    fn read8(&self, offset: usize) -> u8;
    /// Write an 8-bit register.
    fn write8(&self, offset: usize, value: u8);

    /// Read a 64-bit register.
    ///
    /// The default performs two 32-bit reads, low half first. Callers on
    /// targets with native 64-bit MMIO should override it; some devices
    /// require a single 64-bit access for correctness.
    #[inline]
    fn read64(&self, offset: usize) -> u64 {
        let lo = u64::from(self.read32(offset));
        let hi = u64::from(self.read32(offset + 4));
        lo | (hi << 32)
    }
    /// Write a 64-bit register.
    ///
    /// The default performs two 32-bit writes, low half first. See
    /// [`Mmio::read64`].
    #[inline]
    fn write64(&self, offset: usize, value: u64) {
        self.write32(offset, value as u32);
        self.write32(offset + 4, (value >> 32) as u32);
    }

    /// Read a typed register.
    #[inline(always)]
    fn read<T: Access>(&self, reg: Reg<T>) -> T
    where
        Self: Sized,
    {
        T::read_from(self, reg.offset)
    }
    /// Write a typed register.
    #[inline(always)]
    fn write<T: Access>(&self, reg: Reg<T>, value: T)
    where
        Self: Sized,
    {
        T::write_to(self, reg.offset, value);
    }
    /// Read-modify-write a typed register.
    #[inline(always)]
    fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T)
    where
        Self: Sized,
    {
        self.write(reg, f(self.read(reg)));
    }

    /// A sub-region starting `offset` bytes into this one.
    #[inline(always)]
    fn window(&self, offset: usize) -> Window<&Self> {
        Window::new(self, offset)
    }
}

impl<M: Mmio + ?Sized> Mmio for &M {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        (**self).read32(offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        (**self).write32(offset, value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        (**self).read16(offset)
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        (**self).write16(offset, value);
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        (**self).read8(offset)
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        (**self).write8(offset, value);
    }
    #[inline(always)]
    fn read64(&self, offset: usize) -> u64 {
        (**self).read64(offset)
    }
    #[inline(always)]
    fn write64(&self, offset: usize, value: u64) {
        (**self).write64(offset, value);
    }
}

/// A register region that is a fixed-offset sub-range of another.
///
/// `Window<&M>` borrows; `Window<M>` owns. Both are zero-size on top of `M`
/// plus one `usize`, and every access folds the base into the offset at
/// compile time when the base is constant.
#[derive(Debug, Clone, Copy)]
pub struct Window<M> {
    inner: M,
    base: usize,
}

impl<M: Mmio> Window<M> {
    /// View `inner` starting `base` bytes in.
    #[inline(always)]
    pub const fn new(inner: M, base: usize) -> Self {
        Self { inner, base }
    }
    /// The underlying region.
    #[inline(always)]
    pub fn inner(&self) -> &M {
        &self.inner
    }
    /// Byte offset of this window inside the underlying region.
    #[inline(always)]
    pub const fn base(&self) -> usize {
        self.base
    }
    /// Consume the window, returning the underlying region.
    #[inline(always)]
    pub fn into_inner(self) -> M {
        self.inner
    }
}

impl<M: Mmio> Mmio for Window<M> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.inner.read32(self.base + offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.inner.write32(self.base + offset, value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        self.inner.read16(self.base + offset)
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        self.inner.write16(self.base + offset, value);
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        self.inner.read8(self.base + offset)
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        self.inner.write8(self.base + offset, value);
    }
    #[inline(always)]
    fn read64(&self, offset: usize) -> u64 {
        self.inner.read64(self.base + offset)
    }
    #[inline(always)]
    fn write64(&self, offset: usize, value: u64) {
        self.inner.write64(self.base + offset, value);
    }
}

/// A typed register offset.
///
/// `T` is the register's value type: a primitive or a [`bitfield!`] newtype.
/// Declaring registers as `const` [`Reg`]s puts each offset in exactly one
/// place and makes the value type part of the access.
///
/// ```
/// use pure_hw::mmio::Reg;
/// const CAP: Reg<u64> = Reg::new(0x00);
/// const VS: Reg<u32> = Reg::new(0x08);
/// ```
///
/// [`bitfield!`]: crate::bitfield
pub struct Reg<T> {
    /// Byte offset within the region.
    pub offset: usize,
    _ty: core::marker::PhantomData<fn() -> T>,
}

impl<T> Clone for Reg<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for Reg<T> {}
impl<T> PartialEq for Reg<T> {
    fn eq(&self, o: &Self) -> bool {
        self.offset == o.offset
    }
}
impl<T> Eq for Reg<T> {}
impl<T> core::fmt::Debug for Reg<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Reg({:#x})", self.offset)
    }
}

impl<T> Reg<T> {
    /// A register at byte `offset`.
    #[must_use]
    pub const fn new(offset: usize) -> Self {
        Self {
            offset,
            _ty: core::marker::PhantomData,
        }
    }
    /// The register `n` strides further on (for register arrays such as
    /// doorbells or per-port blocks).
    #[must_use]
    #[inline(always)]
    pub const fn at(self, n: usize, stride: usize) -> Self {
        Self::new(self.offset + n * stride)
    }
}

/// Values that can be read from and written to an [`Mmio`] region.
///
/// Implemented for the primitive widths and for every [`bitfield!`] type.
///
/// [`bitfield!`]: crate::bitfield
pub trait Access: Sized {
    /// Read a value of this type from `mmio` at `offset`.
    fn read_from<M: Mmio + ?Sized>(mmio: &M, offset: usize) -> Self;
    /// Write `value` to `mmio` at `offset`.
    fn write_to<M: Mmio + ?Sized>(mmio: &M, offset: usize, value: Self);
}

macro_rules! impl_access {
    ($($t:ty => $r:ident, $w:ident;)*) => {$(
        impl Access for $t {
            #[inline(always)]
            fn read_from<M: Mmio + ?Sized>(mmio: &M, offset: usize) -> Self { mmio.$r(offset) }
            #[inline(always)]
            fn write_to<M: Mmio + ?Sized>(mmio: &M, offset: usize, value: Self) { mmio.$w(offset, value) }
        }
    )*};
}
impl_access! {
    u8 => read8, write8;
    u16 => read16, write16;
    u32 => read32, write32;
    u64 => read64, write64;
}
