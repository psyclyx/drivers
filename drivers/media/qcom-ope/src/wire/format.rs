//! OPE bus packing codes and component selection.
//! Linux `ope_hw_100.h`, `ope_bus_rd.c` and `ope_bus_wr.c`.
use csi2::{Bayer, Raw};

/// Pixel order encoded in CCIF metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pattern {
    /// Raw sensor mosaic.
    Bayer(Bayer),
    /// Y Cb Y Cr.
    YcbYcr,
    /// Y Cr Y Cb.
    YcrYcb,
    /// Cb Y Cr Y.
    CbYCrY,
    /// Cr Y Cb Y.
    CrYCbY,
}
impl Pattern {
    /// Unshifted pixel-pattern selector.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Bayer(Bayer::Rggb) => 0,
            Self::Bayer(Bayer::Grbg) => 1,
            Self::Bayer(Bayer::Bggr) => 2,
            Self::Bayer(Bayer::Gbrg) => 3,
            Self::YcbYcr => 4,
            Self::YcrYcb => 5,
            Self::CbYCrY => 6,
            Self::CrYCbY => 7,
        }
    }
}

/// Eight-bit interleaved chroma in a two-plane buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chroma {
    /// Cb then Cr.
    Nv12,
    /// Cr then Cb.
    Nv21,
}
impl Chroma {
    /// NV12 uses the odd/even swap on read client 1.
    #[must_use]
    pub const fn unpack(self) -> Unpack {
        match self {
            Self::Nv12 => Unpack::Swap8,
            Self::Nv21 => Unpack::Plain8,
        }
    }
    /// NV12 uses the odd/even swap on the chroma write client.
    #[must_use]
    pub const fn pack(self) -> Pack {
        match self {
            Self::Nv12 => Pack::Swap8,
            Self::Nv21 => Pack::Plain8,
        }
    }
}

/// Write clients in ascending hardware order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    /// Video luma.
    VideoY,
    /// Video chroma.
    VideoC,
    /// Display luma.
    DisplayY,
    /// Display chroma.
    DisplayC,
    /// ARGB.
    Argb,
    /// Row sum statistics.
    RowSum,
    /// Intensity histogram.
    Histogram,
    /// Local tone mapping statistics.
    Ltm,
}
impl Port {
    /// All write masters.
    pub const ALL: [Self; 8] = [
        Self::VideoY,
        Self::VideoC,
        Self::DisplayY,
        Self::DisplayC,
        Self::Argb,
        Self::RowSum,
        Self::Histogram,
        Self::Ltm,
    ];
}

/// Position within a sample container.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Alignment {
    /// Least significant bits.
    #[default]
    Low,
    /// Most significant bits.
    High,
}

const fn row(width: u16, (n, b): (u8, u8)) -> Option<u32> {
    if width == 0 || !width.is_multiple_of(n as u16) {
        return None;
    }
    Some((width as u32 / n as u32) * b as u32)
}

/// Input unpacker codes from `ope_bus_rd.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Unpack {
    /// 128-bit bypass unit.
    Plain128 = 0,
    /// Eight-bit sample.
    Plain8 = 1,
    /// Ten bits in a halfword.
    Plain10 = 2,
    /// Twelve bits in a halfword.
    Plain12 = 3,
    /// Fourteen bits in a halfword.
    Plain14 = 4,
    /// Twenty bits in a dword.
    Plain20 = 5,
    /// Four ten-bit channels in halfwords.
    Argb10 = 6,
    /// Four twelve-bit channels in halfwords.
    Argb12 = 7,
    /// Four fourteen-bit channels in halfwords.
    Argb14 = 8,
    /// One dword.
    Plain32 = 9,
    /// One doubleword.
    Plain64 = 10,
    /// Three ten-bit samples in a dword.
    Tp10 = 11,
    /// MIPI RAW8.
    Mipi8 = 12,
    /// MIPI RAW10.
    Mipi10 = 13,
    /// MIPI RAW12.
    Mipi12 = 14,
    /// MIPI RAW14.
    Mipi14 = 15,
    /// Full sixteen-bit sample.
    Plain16 = 16,
    /// 128-bit bypass with odd and even components swapped.
    Swap128 = 17,
    /// Eight-bit sample with adjacent components swapped.
    Swap8 = 18,
}
impl Unpack {
    /// Samples and bytes per complete packing group.
    #[must_use]
    pub const fn group(self) -> (u8, u8) {
        match self {
            Self::Plain128 | Self::Swap128 => (1, 16),
            Self::Plain8 => (1, 1),
            Self::Plain10 | Self::Plain12 | Self::Plain14 | Self::Plain16 => (1, 2),
            Self::Plain20 | Self::Plain32 => (1, 4),
            Self::Argb10 | Self::Argb12 | Self::Argb14 | Self::Plain64 => (1, 8),
            Self::Tp10 => (3, 4),
            Self::Mipi8 => Raw::Bits8.group(),
            Self::Mipi10 => Raw::Bits10.group(),
            Self::Mipi12 => Raw::Bits12.group(),
            Self::Mipi14 => Raw::Bits14.group(),
            Self::Swap8 => (2, 2),
        }
    }
    /// Bytes per complete row. Width is a sample count.
    #[must_use]
    pub const fn bytes(self, width: u16) -> Option<u32> {
        row(width, self.group())
    }
    /// UNPACK_CFG word.
    #[must_use]
    pub const fn word(self, alignment: Alignment) -> u32 {
        self as u32 | ((alignment as u32) << 5)
    }
}

/// Output packer codes from `ope_bus_wr.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Pack {
    /// 128-bit bypass unit.
    Plain128 = 0,
    /// Eight-bit sample.
    Plain8 = 1,
    /// Eight-bit sample with adjacent components swapped.
    Swap8 = 2,
    /// Eight-bit extraction from a ten-bit source.
    Plain8From10 = 3,
    /// Swapped eight-bit extraction from a ten-bit source.
    Swap8From10 = 4,
    /// Ten bits in a halfword.
    Plain10 = 5,
    /// Twelve bits in a halfword.
    Plain12 = 6,
    /// Fourteen bits in a halfword.
    Plain14 = 7,
    /// Full sixteen-bit sample.
    Plain16 = 8,
    /// One dword.
    Plain32 = 9,
    /// One doubleword.
    Plain64 = 10,
    /// Three ten-bit samples in a dword.
    Tp10 = 11,
    /// MIPI RAW10.
    Mipi10 = 12,
    /// MIPI RAW12.
    Mipi12 = 13,
}
impl Pack {
    /// Samples and bytes per complete packing group.
    #[must_use]
    pub const fn group(self) -> (u8, u8) {
        match self {
            Self::Plain128 => (1, 16),
            Self::Plain8 | Self::Plain8From10 => (1, 1),
            Self::Swap8 | Self::Swap8From10 => (2, 2),
            Self::Plain10 | Self::Plain12 | Self::Plain14 | Self::Plain16 => (1, 2),
            Self::Plain32 => (1, 4),
            Self::Plain64 => (1, 8),
            Self::Tp10 => (3, 4),
            Self::Mipi10 => Raw::Bits10.group(),
            Self::Mipi12 => Raw::Bits12.group(),
        }
    }
    /// Bytes per complete row. Width is a sample count.
    #[must_use]
    pub const fn bytes(self, width: u16) -> Option<u32> {
        row(width, self.group())
    }
    /// PACK_CFG word.
    #[must_use]
    pub const fn word(self, alignment: Alignment) -> u32 {
        self as u32 | ((alignment as u32) << 4)
    }
}
