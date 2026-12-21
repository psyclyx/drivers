//! Dynamic register apertures. LWIS describes offsets at integration
//! time. Every write can publish shared data to the underlying device.
//! Linux `validate_offset`, `lwis_ioreg_read` and `lwis_ioreg_write`.
use crate::{Error, Invalid, Result, Unsupported, Width};
use hw::Mmio;

hw::regs! {
    /// One dynamic device register region, in bytes.
    pub map IOREG{
        /// Native width is selected per supplied block.
        REGISTER: u8=0x000,region;
    }
}
/// Register blocks per LWIS device in `lwis_commands.h`.
pub const MAX_BLOCKS: usize = 20;

/// Removal detection policy for a register region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Guard {
    /// The device reserves a full native word of ones for an absent
    /// mapping. Do not select this for masks or data that can be all ones.
    RejectAllOnes,
    /// A side-effect-free native register, never all ones, at this
    /// relative offset. Set mask to zero to skip the identity comparison.
    Probe {
        /// Aligned, read-only offset.
        offset: usize,
        /// Identity mask.
        mask: u64,
        /// Expected field, in register position.
        expected: u64,
    },
}
impl Guard {
    /// Presence check with no revision constraint.
    #[must_use]
    pub const fn present(offset: usize) -> Self {
        Self::Probe {
            offset,
            mask: 0,
            expected: 0,
        }
    }
}

/// Location and requested subword width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Register {
    /// Index in the caller's block array.
    pub block: u8,
    /// Byte offset.
    pub offset: usize,
    /// Requested width, no larger than the native width.
    pub width: Width,
}
impl Register {
    /// A register or subword at a byte offset.
    #[must_use]
    pub const fn new(block: u8, offset: usize, width: Width) -> Self {
        Self {
            block,
            offset,
            width,
        }
    }
    /// A 32-bit field.
    #[must_use]
    pub const fn dword(block: u8, offset: usize) -> Self {
        Self::new(block, offset, Width::W32)
    }
    /// Value mask at the requested width.
    #[must_use]
    pub const fn mask(self) -> u64 {
        mask(self.width)
    }
}

/// Width mask without shifting by 64 for a native 64-bit word.
#[must_use]
pub const fn mask(width: Width) -> u64 {
    u64::MAX >> (64 - 8 * width.bytes())
}

/// Validated native-word location for a scalar field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field {
    /// Native register offset.
    pub offset: usize,
    /// Bit shift within the register.
    pub(crate) shift: u32,
    /// Right-aligned subword mask.
    pub(crate) mask: u64,
}
impl Field {
    /// Verify the entire native access before any read-modify-write.
    pub fn new(bytes: usize, native: Width, offset: usize, width: Width) -> Result<Self> {
        let n = native.bytes();
        let start = offset & !(n - 1);
        let byte = offset - start;
        if byte + width.bytes() > n {
            return Err(Invalid::Width.into());
        }
        if start.checked_add(n).is_none_or(|end| end > bytes) {
            return Err(Invalid::Offset(offset).into());
        }
        Ok(Self {
            offset: start,
            shift: (byte * 8) as u32,
            mask: mask(width),
        })
    }
    /// Extract the right-aligned value.
    #[inline]
    #[must_use]
    pub const fn get(self, v: u64) -> u64 {
        (v >> self.shift) & self.mask
    }
    /// Preserve every unrelated bit while updating a subfield.
    #[inline]
    #[must_use]
    pub const fn replace(self, old: u64, selected: u64, value: u64) -> u64 {
        let bits = selected & self.mask;
        (old & !(bits << self.shift)) | ((value & bits) << self.shift)
    }
}

/// Kernel-authorized aperture. The native address is always naturally
/// aligned. Narrower accesses operate within one native word.
#[derive(Debug, Clone, Copy)]
pub struct Block<M> {
    regs: M,
    bytes: usize,
    native: Width,
    guard: Guard,
    read_only: bool,
}
impl<M> Block<M> {
    /// Construct a block without accessing its registers.
    pub const fn new(regs: M, bytes: usize, native: Width, guard: Guard) -> Self {
        Self {
            regs,
            bytes,
            native,
            guard,
            read_only: false,
        }
    }
    /// Restrict the entire block to reads.
    #[must_use]
    pub const fn read_only(mut self) -> Self {
        self.read_only = true;
        self
    }
    /// Native bus access width.
    #[must_use]
    pub const fn width(&self) -> Width {
        self.native
    }
    /// Region size.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.bytes
    }
    /// Return the caller mapping.
    pub fn into_inner(self) -> M {
        self.regs
    }
    pub(crate) fn validate(&self, index: usize) -> Result<()> {
        if self.bytes < self.native.bytes() || !self.bytes.is_multiple_of(self.native.bytes()) {
            return Err(Invalid::Block(index).into());
        }
        if let Guard::Probe {
            offset,
            mask: bits,
            expected,
        } = self.guard
        {
            Field::new(self.bytes, self.native, offset, self.native)?;
            if bits & !mask(self.native) != 0 || expected & !bits != 0 {
                return Err(Invalid::Block(index).into());
            }
        }
        Ok(())
    }
    pub(crate) fn probe_offset(&self) -> Option<usize> {
        match self.guard {
            Guard::Probe { offset, .. } => Some(offset),
            Guard::RejectAllOnes => None,
        }
    }
    pub(crate) fn field(&self, reg: Register, writing: bool) -> Result<Field> {
        let f = Field::new(self.bytes, self.native, reg.offset, reg.width)?;
        if writing {
            if self.read_only {
                return Err(Invalid::ReadOnly(reg.block).into());
            }
            if self.probe_offset() == Some(f.offset) {
                return Err(Invalid::Reserved(f.offset).into());
            }
        }
        Ok(f)
    }
}

impl<M: Mmio> Block<M> {
    #[inline]
    fn load(&self, offset: usize) -> u64 {
        match self.native {
            Width::W8 => u64::from(self.regs.read8(offset)),
            Width::W16 => u64::from(self.regs.read16(offset)),
            Width::W32 => u64::from(self.regs.read32(offset)),
            Width::W64 => self.regs.read64(offset),
        }
    }
    #[inline]
    fn store(&self, offset: usize, value: u64) {
        match self.native {
            Width::W8 => self.regs.write8(offset, value as u8),
            Width::W16 => self.regs.write16(offset, value as u16),
            Width::W32 => self.regs.write32(offset, value as u32),
            Width::W64 => self.regs.write64(offset, value),
        }
    }
    pub(crate) fn probe(&self, index: usize) -> Result<()> {
        if let Guard::Probe {
            offset,
            mask: bits,
            expected,
        } = self.guard
        {
            let value = self.load(offset);
            if value == mask(self.native) {
                return Err(Error::Gone);
            }
            if value & bits != expected {
                return Err(Unsupported::Identity {
                    block: index,
                    value,
                }
                .into());
            }
        }
        Ok(())
    }
    #[inline]
    fn native_read(&self, reg: Register, offset: usize) -> Result<u64> {
        let v = self.load(offset);
        if v == mask(self.native) {
            let Some(probe) = self.probe_offset() else {
                return Err(Error::Gone);
            };
            if offset == probe {
                return Err(Error::Gone);
            }
            self.probe(usize::from(reg.block))?;
        }
        Ok(v)
    }
    #[inline]
    pub(crate) fn read(&self, reg: Register) -> Result<u64> {
        let f = self.field(reg, false)?;
        Ok(f.get(self.native_read(reg, f.offset)?))
    }
    #[inline]
    pub(crate) fn write(&self, reg: Register, bits: u64, value: u64) -> Result<()> {
        let f = self.field(reg, true)?;
        let old = if reg.width == self.native && bits & f.mask == f.mask {
            0
        } else {
            self.native_read(reg, f.offset)?
        };
        self.store(f.offset, f.replace(old, bits, value));
        Ok(())
    }
    // An IRQ clear port is W1C or a dedicated clear alias. Reading it
    // for a subword RMW could acknowledge adjacent, unobserved bits.
    #[inline]
    pub(crate) fn clear(&self, reg: Register, bits: u64) -> Result<()> {
        let f = self.field(reg, true)?;
        self.store(f.offset, (bits & f.mask) << f.shift);
        Ok(())
    }
}

#[inline]
pub(crate) fn block<M>(blocks: &[Block<M>], i: u8) -> Result<&Block<M>> {
    blocks
        .get(usize::from(i))
        .ok_or_else(|| Invalid::Block(usize::from(i)).into())
}
