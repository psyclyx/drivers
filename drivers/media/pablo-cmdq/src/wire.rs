//! Queue and C-loader wire layouts. Linux `pablo-mmio.h`,
//! `pmio-cache.c` and `is-hw-api-mcscaler-v11_0.c`.
//!
//! A command loads one contiguous table of 16-byte little-endian
//! headers. Each points at a 64-byte payload. A type map uses one
//! two-bit field per dword and one for each active word.
use crate::{Invalid, Result};
use hw::BusAddr;

/// DMA bytes per C-loader header.
pub const HEADER: usize = 16;
/// DMA bytes per C-loader payload.
pub const PAYLOAD: usize = 64;
/// Twelve bits of header count per command.
pub const MAX_HEADERS: usize = 0xfff;
/// Fast readout uses the sixteen-entry normal queue.
pub const MAX_FRAMES: u8 = 16;

/// How to encode the two C-loader DMA addresses. This setting is
/// independent of the image channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Addressing {
    /// Byte addresses, Linux `dma_addr_shift = 0`.
    Bits32,
    /// Aligned addresses in 16-byte units, Linux `DVA_36BIT_HIGH`.
    Bits36,
}
impl Addressing {
    const fn shift(self) -> u32 {
        match self {
            Self::Bits32 => 0,
            Self::Bits36 => 4,
        }
    }
    /// Checked conversion for a non-null, sixteen-byte aligned address.
    #[inline]
    pub fn encode(self, address: BusAddr) -> Result<u32> {
        if address.0 == 0 || !address.is_aligned(16) {
            return Err(Invalid::Mapping.into());
        }
        u32::try_from(address.0 >> self.shift()).map_err(|_| Invalid::Mapping.into())
    }
    /// Reconstruct a device address.
    #[inline]
    #[must_use]
    pub const fn decode(self, word: u32) -> BusAddr {
        BusAddr((word as u64) << self.shift())
    }
}

/// One C-loader allocation. Headers precede payloads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    pub(crate) capacity: usize,
    pub(crate) addressing: Addressing,
    pub(crate) base: BusAddr,
    pub(crate) register_base: u32,
}
impl Layout {
    /// Validate an entire mapping. `register_base` is the C-loader's
    /// 32-bit view of the IP window, distinct from CPU and DMA addresses.
    pub fn new(
        addressing: Addressing,
        register_base: u32,
        base: BusAddr,
        bytes: usize,
    ) -> Result<Self> {
        addressing.encode(base)?;
        let capacity = (bytes / (HEADER + PAYLOAD)).min(MAX_HEADERS);
        if capacity == 0
            || !register_base.is_multiple_of(4)
            || register_base.checked_add(0xfffc).is_none()
        {
            return Err(Invalid::Mapping.into());
        }
        let used = capacity * (HEADER + PAYLOAD);
        addressing.encode(base.offset((used - 16) as u64))?;
        Ok(Self {
            capacity,
            addressing,
            base,
            register_base,
        })
    }
    /// Available headers, with a separate payload per header.
    #[must_use]
    pub const fn capacity(self) -> usize {
        self.capacity
    }
    /// Offset of the first payload.
    #[must_use]
    pub const fn payload(self) -> usize {
        self.capacity * HEADER
    }
    /// Total bytes used in the allocation, including unused headers.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.capacity * (HEADER + PAYLOAD)
    }
}

/// Header transfer type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Mode {
    /// Increment a 32-bit register address after every value.
    Increment = 8,
    /// Alternate register addresses and values.
    Pairs = 9,
    /// Repeated writes to a FIFO or indirect data port.
    Repeat = 11,
}

/// Decoded C-loader header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Frame identity.
    pub frame: u16,
    /// Register selection.
    pub mode: Mode,
    /// Encoded payload address.
    pub payload: u32,
    /// First register for a span, zero for address/value pairs.
    pub register: u32,
    /// Active dwords, counting both addresses and values in pairs.
    pub words: u8,
}
impl Header {
    #[inline]
    fn check(self) -> Result<Self> {
        let pairs = self.mode == Mode::Pairs;
        if self.words == 0
            || self.words > 16
            || self.payload == 0
            || !self.register.is_multiple_of(4)
            || (pairs && (self.register != 0 || !self.words.is_multiple_of(2)))
            || (self.mode == Mode::Increment
                && self
                    .register
                    .checked_add(u32::from(self.words - 1) * 4)
                    .is_none())
        {
            return Err(Invalid::Header.into());
        }
        Ok(self)
    }
    /// Encode four dwords for little-endian DMA storage.
    #[inline]
    pub fn encode(self) -> Result<[u32; 4]> {
        self.check()?;
        Ok([
            u32::from(self.frame) | ((self.mode as u32) << 16),
            self.payload,
            self.register,
            0x5555_5555 >> (2 * (16 - self.words)),
        ])
    }
    /// Reject holes, disabled first words, illegal modes and odd pairs.
    #[inline]
    pub fn decode([tag, payload, register, map]: [u32; 4]) -> Result<Self> {
        let mode = match tag >> 16 {
            8 => Mode::Increment,
            9 => Mode::Pairs,
            11 => Mode::Repeat,
            _ => return Err(Invalid::Header.into()),
        };
        let header = Self {
            frame: tag as u16,
            mode,
            payload,
            register,
            words: map.count_ones() as u8,
        };
        if header.encode()?[3] != map {
            return Err(Invalid::Header.into());
        }
        Ok(header)
    }
}

/// Three command words written to queue zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// Encoded table address. Zero selects direct APB writes.
    pub address: u32,
    /// Number of headers. Zero for direct writes.
    pub headers: u16,
    /// Client frame ID.
    pub frame: u16,
    /// Enabled interrupt groups for this frame.
    pub groups: u8,
    /// Fast readout index.
    pub index: u8,
}
impl Command {
    /// Encode `H`, `M` and `L` in register order. Only DMA direct
    /// (1) and APB direct (3) modes are used.
    #[inline]
    pub fn encode(self) -> Result<[u32; 3]> {
        if (self.address == 0) != (self.headers == 0)
            || usize::from(self.headers) > MAX_HEADERS
            || self.index >= MAX_FRAMES
        {
            return Err(Invalid::Header.into());
        }
        let mode = if self.address == 0 { 3 } else { 1 };
        Ok([
            self.address,
            u32::from(self.headers) | (mode << 12) | (u32::from(self.frame) << 16),
            u32::from(self.groups) | (u32::from(self.index) << 8),
        ])
    }
    /// Decode commands in the accepted subset, including reserved-bit checks.
    #[inline]
    pub fn decode(words: [u32; 3]) -> Result<Self> {
        let [address, m, l] = words;
        let cmd = Self {
            address,
            headers: (m & 0xfff) as u16,
            frame: (m >> 16) as u16,
            groups: l as u8,
            index: ((l >> 8) & 15) as u8,
        };
        if cmd.encode()? != words {
            return Err(Invalid::Header.into());
        }
        Ok(cmd)
    }
}

/// Suppress intermediate frame start and end interrupts in a burst.
/// Linux `is_scaler_start`.
#[inline]
pub fn groups(group_mask: u8, index: u8, count: u8) -> Result<u8> {
    if count > MAX_FRAMES || index >= count {
        return Err(Invalid::Count.into());
    }
    Ok(if count == 1 {
        group_mask
    } else if index == 0 {
        1
    } else if index + 1 == count {
        2
    } else {
        0
    })
}

/// Verify that every command stays in an IP-local register bank.
/// The main controls at 0x200 and blocks from 0x1000 are disjoint.
/// Common controls, IRQ banks and security registers are excluded.
#[inline]
pub fn region(offset: usize, words: usize) -> Result<()> {
    let end = match offset {
        0x200..=0x2ff => 0x300,
        0x1000..=0xffff => 0x1_0000,
        _ => return Err(Invalid::Register(offset).into()),
    };
    if !offset.is_multiple_of(4) || words == 0 || words > (end - offset) / 4 {
        return Err(Invalid::Register(offset).into());
    }
    Ok(())
}
