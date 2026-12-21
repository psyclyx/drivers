//! HALO RAM windows, DSP-word offsets and algorithm bounds.
//!
//! linux: cs35l41.h DSP1_*MEM, cs40l26.h DSP1_*MEM, wm_halo_region_to_reg,
//! cl_dsp_algo_parse and cl_dsp_coeff_file_parse.
use crate::{
    Error, Register, Result, Space,
    wire::{Block, Control},
};

/// Chip memory map and algorithm matching rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Amplifier using wm_adsp HALO.
    Cs35l41,
    /// Haptic using cl_dsp HALO.
    Cs40l26,
}
/// First word of the HALO identifier and algorithm list.
pub const XM: Register = Register::new(0x0280_0000);
/// DSP algorithm table terminator.
pub const END: u32 = 0xbe_dead;

impl Layout {
    /// CS40L26 shares coefficients across firmware variants.
    pub const fn id_mask(self) -> u32 {
        match self {
            Self::Cs35l41 => u32::MAX,
            Self::Cs40l26 => 0xffff,
        }
    }
    /// Base, number of addressable bytes and bytes per DSP word.
    pub const fn window(self, space: Space) -> (u32, u32, u32) {
        match space {
            Space::X => (
                XM.offset as u32,
                match self {
                    Self::Cs35l41 => 0x3ff8,
                    Self::Cs40l26 => 0x8000,
                },
                4,
            ),
            Space::Y => (0x0340_0000, 0x1ff8, 4),
            Space::PackedX => (
                0x0200_0000,
                match self {
                    Self::Cs35l41 => 0x2ff4,
                    Self::Cs40l26 => 0x6000,
                },
                3,
            ),
            Space::PackedY => (0x02c0_0000, 0x17f4, 3),
            Space::Program => (0x0380_0000, 0x4fec, 5),
        }
    }
    /// Resolve a word offset and optional byte displacement. No transfer
    /// can cross out of the window, even for overflow-sized inputs.
    pub fn register(self, space: Space, word: u32, byte: u32, len: usize) -> Result<Register> {
        let (base, limit, stride) = self.window(space);
        let mut addr = word.checked_mul(stride).ok_or(Error::Range)?;
        if stride == 3 && self == Self::Cs35l41 {
            addr &= !3;
        }
        addr = addr.checked_add(byte).ok_or(Error::Range)?;
        if stride == 3 && self == Self::Cs40l26 {
            addr &= !3;
        }
        if addr & 3 != 0
            || len == 0
            || len & 3 != 0
            || addr >= limit
            || len > (limit - addr) as usize
        {
            return Err(Error::Range);
        }
        Ok(Register::new((base + addr) as usize))
    }
}

/// One six-word HALO algorithm entry. Offsets and extents are in DSP words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Algorithm {
    /// Firmware or algorithm ID.
    pub id: u32,
    /// 24-bit version.
    pub version: u32,
    /// First X word.
    pub x: u32,
    /// Size of the X region.
    pub x_words: u32,
    /// First Y word.
    pub y: u32,
    /// Size of the Y region.
    pub y_words: u32,
}
impl Algorithm {
    /// Initial value for caller-provided storage.
    pub const EMPTY: Self = Self {
        id: 0,
        version: 0,
        x: 0,
        x_words: 0,
        y: 0,
        y_words: 0,
    };
    /// HALO reports words in register order.
    pub fn decode(data: &[u8; 24]) -> Self {
        let [id, version, x, x_words, y, y_words] = core::array::from_fn(|i| {
            let j = i * 4;
            u32::from_be_bytes([data[j], data[j + 1], data[j + 2], data[j + 3]])
        });
        Self {
            id,
            version,
            x,
            x_words,
            y,
            y_words,
        }
    }
    fn area(self, space: Space) -> Result<(u32, u32)> {
        match space {
            Space::X | Space::PackedX => Ok((self.x, self.x_words)),
            Space::Y | Space::PackedY => Ok((self.y, self.y_words)),
            Space::Program => Err(Error::Range),
        }
    }
    fn locate(self, layout: Layout, space: Space, offset: u32, len: usize) -> Result<Register> {
        let (base, words) = self.area(space)?;
        let stride = layout.window(space).2;
        let bytes = words.checked_mul(stride).ok_or(Error::Range)?;
        if offset > bytes || len > (bytes - offset) as usize {
            return Err(Error::Range);
        }
        layout.register(space, base, offset, len)
    }
    /// Resolve the entire span of a named control.
    pub fn control(self, layout: Layout, c: Control<'_>) -> Result<Register> {
        if (self.id ^ c.id) & layout.id_mask() != 0 {
            return Err(Error::Algorithm(c.id));
        }
        let offset = u32::from(c.offset) * layout.window(c.space).2;
        let len = c.len.checked_next_multiple_of(4).ok_or(Error::Range)?;
        self.locate(layout, c.space, offset, len as usize)
    }
    /// WMDR offsets are bytes, unlike WMFW control offsets.
    pub fn block(self, layout: Layout, b: Block<'_>) -> Result<Register> {
        if (self.id ^ b.id) & layout.id_mask() != 0 {
            return Err(Error::Algorithm(b.id));
        }
        if layout == Layout::Cs40l26 && (self.version ^ b.version) & 0xff_0000 != 0 {
            return Err(Error::Revision);
        }
        self.locate(layout, b.space, u32::from(b.offset), b.bytes.len())
    }
}
