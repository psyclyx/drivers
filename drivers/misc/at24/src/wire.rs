//! Linux `drivers/misc/eeprom/at24.c`, AT24_CHIP_DATA,
//! `at24_translate_offset` and `at24_adjust_{read,write}_count`.

use crate::Invalid;
use i2c::Addr;

/// Linux at24_io_limit. One driver-side staging buffer also holds up
/// to two bytes of address.
pub const MAX_IO: usize = 128;

/// Standard AT24 density variants, named by their capacity in kilobits.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// 128 bytes.
    C01,
    /// 256 bytes.
    C02,
    /// Two 256-byte banks.
    C04,
    /// Four 256-byte banks.
    C08,
    /// Eight 256-byte banks.
    C16,
    /// 4096 bytes.
    C32,
    /// 8192 bytes.
    C64,
    /// 16384 bytes.
    C128,
    /// 32768 bytes.
    C256,
    /// 65536 bytes.
    C512,
    /// Two 65536-byte banks.
    C1024,
    /// Four 65536-byte banks.
    C2048,
}
impl Chip {
    /// Complete capacity in bytes.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        128 << self as u8
    }
    /// Number of register-address bytes sent before data.
    #[must_use]
    pub const fn address_len(self) -> u8 {
        if self.bytes() <= 2048 { 1 } else { 2 }
    }
    /// The number of bytes accessible at one I²C address.
    #[must_use]
    pub const fn bank_size(self) -> u32 {
        let span = 1 << (self.address_len() * 8);
        if self.bytes() < span {
            self.bytes()
        } else {
            span
        }
    }
    /// Number of consecutive seven-bit target addresses to reserve.
    #[must_use]
    pub const fn banks(self) -> u8 {
        (self.bytes() >> self.bank_size().trailing_zeros()) as u8
    }
}

/// A validated memory organisation and per-transaction limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    chip: Chip,
    base: u8,
    page: u16,
    limit: u16,
}

/// A single addressable operation within one bank and optionally one page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Chunk {
    /// The bank's target address.
    pub target: Addr,
    /// Offset in that target.
    pub index: u16,
    /// Number of data bytes in the transaction.
    pub len: usize,
    prefix: [u8; 2],
    first: usize,
}
impl Chunk {
    /// Register address bytes, big endian for 16-bit indices.
    #[inline]
    #[must_use]
    pub fn prefix(&self) -> &[u8] {
        &self.prefix[self.first..]
    }
}
impl Geometry {
    /// Validate the address span and the page and request sizes.
    pub fn new(chip: Chip, base: Addr, page: u16, limit: u16) -> Result<Self, Invalid> {
        if !base.is_valid_strict() {
            return Err(Invalid::Base(base.raw()));
        }
        let base = base.seven_bit().ok_or(Invalid::Base(base.raw()))?;
        if base & (chip.banks() - 1) != 0 {
            return Err(Invalid::Base(u16::from(base)));
        }
        if !page.is_power_of_two() || u32::from(page) > chip.bank_size() {
            return Err(Invalid::Page(page));
        }
        if limit == 0 || usize::from(limit) > MAX_IO {
            return Err(Invalid::Limit(limit));
        }
        Ok(Self {
            chip,
            base,
            page,
            limit,
        })
    }
    /// Detect all overflows before any I²C transaction.
    #[inline]
    pub const fn check(self, offset: u32, len: usize) -> Result<(), Invalid> {
        if offset > self.chip.bytes() || len > (self.chip.bytes() - offset) as usize {
            Err(Invalid::Range { offset, len })
        } else {
            Ok(())
        }
    }
    /// Size and target of the next nonempty transaction. Reads always
    /// stop at bank boundaries, including parts without read rollover.
    #[inline]
    pub fn chunk(self, offset: u32, len: usize, write: bool) -> Result<Chunk, Invalid> {
        self.check(offset, len)?;
        if len == 0 {
            return Err(Invalid::Range { offset, len });
        }
        let span = self.chip.bank_size();
        let bank = offset >> span.trailing_zeros();
        let index = (offset & (span - 1)) as u16;
        let n = len
            .min(usize::from(self.limit))
            .min((span - u32::from(index)) as usize);
        let n = if write {
            n.min(usize::from(self.page - (index & (self.page - 1))))
        } else {
            n
        };
        let target = Addr::new(self.base + bank as u8);
        Ok(Chunk {
            target,
            index,
            len: n,
            prefix: index.to_be_bytes(),
            first: 2 - usize::from(self.chip.address_len()),
        })
    }
}
