//! CSI-2 packet identification per Linux `include/media/mipi-csi2.h`.
//! Receiver status can include extended channel bits separately.

use crate::Raw;

/// Six-bit packet data type. Unknown and vendor-specific values fit
/// in the same field as standard data types.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataType(u8);

impl DataType {
    /// Frame start.
    pub const FS: Self = Self(0);
    /// Frame end.
    pub const FE: Self = Self(1);
    /// Line start.
    pub const LS: Self = Self(2);
    /// Line end.
    pub const LE: Self = Self(3);
    /// Null long packet.
    pub const NULL: Self = Self(0x10);
    /// Blanking data.
    pub const BLANKING: Self = Self(0x11);
    /// Embedded non-image data.
    pub const EMBEDDED8: Self = Self(0x12);
    /// YUV420 with eight bits per component.
    pub const YUV420_8: Self = Self(0x18);
    /// YUV420 with ten bits per component.
    pub const YUV420_10: Self = Self(0x19);
    /// Legacy YUV420.
    pub const YUV420_LEGACY: Self = Self(0x1a);
    /// Chroma-shifted YUV420, eight bits per component.
    pub const YUV420_8_CS: Self = Self(0x1c);
    /// Chroma-shifted YUV420, ten bits per component.
    pub const YUV420_10_CS: Self = Self(0x1d);
    /// YUV422, eight bits per component.
    pub const YUV422_8: Self = Self(0x1e);
    /// YUV422, ten bits per component.
    pub const YUV422_10: Self = Self(0x1f);
    /// RGB444.
    pub const RGB444: Self = Self(0x20);
    /// RGB555.
    pub const RGB555: Self = Self(0x21);
    /// RGB565.
    pub const RGB565: Self = Self(0x22);
    /// RGB666.
    pub const RGB666: Self = Self(0x23);
    /// RGB888.
    pub const RGB888: Self = Self(0x24);

    /// Construct from a register field, rejecting truncation.
    #[must_use]
    pub const fn new(raw: u8) -> Option<Self> {
        if raw <= 63 { Some(Self(raw)) } else { None }
    }
    /// User-defined data type 0 through 7.
    #[must_use]
    pub const fn user(n: u8) -> Option<Self> {
        if n < 8 { Some(Self(0x30 + n)) } else { None }
    }
    /// Whether this is one of the eight user-defined long data types.
    #[must_use]
    pub const fn is_user(self) -> bool {
        self.0 >= 0x30 && self.0 <= 0x37
    }
    /// Encoded six-bit value.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }
    /// A short packet carries data within its header.
    #[must_use]
    pub const fn short(self) -> bool {
        self.0 < 0x10
    }
    /// Associated raw image format.
    #[must_use]
    pub const fn raw(self) -> Option<Raw> {
        Some(match self.0 {
            0x26 => Raw::Bits28,
            0x27 => Raw::Bits24,
            0x28 => Raw::Bits6,
            0x29 => Raw::Bits7,
            0x2a => Raw::Bits8,
            0x2b => Raw::Bits10,
            0x2c => Raw::Bits12,
            0x2d => Raw::Bits14,
            0x2e => Raw::Bits16,
            0x2f => Raw::Bits20,
            _ => return None,
        })
    }
    /// Data-type field for a raw image.
    #[must_use]
    pub const fn from_raw(raw: Raw) -> Self {
        Self(match raw {
            Raw::Bits6 => 0x28,
            Raw::Bits7 => 0x29,
            Raw::Bits8 => 0x2a,
            Raw::Bits10 => 0x2b,
            Raw::Bits12 => 0x2c,
            Raw::Bits14 => 0x2d,
            Raw::Bits16 => 0x2e,
            Raw::Bits20 => 0x2f,
            Raw::Bits24 => 0x27,
            Raw::Bits28 => 0x26,
        })
    }
}

/// A virtual channel and its six-bit data type. Supports up to five
/// VC bits. Each receiver checks its own channel limit before use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketId {
    vc: u8,
    dt: DataType,
}
impl PacketId {
    /// Select a channel and data type.
    #[must_use]
    pub const fn new(vc: u8, dt: DataType) -> Option<Self> {
        if vc <= 31 {
            Some(Self { vc, dt })
        } else {
            None
        }
    }
    /// Decode the conventional header and separately captured higher
    /// channel bits. Supply zero for basic virtual channels.
    #[must_use]
    pub const fn decode(di: u8, extension: u8) -> Option<Self> {
        if extension > 7 {
            return None;
        }
        Self::new((di >> 6) | (extension << 2), DataType(di & 63))
    }
    /// Keep the same virtual channel for a different packet type.
    #[must_use]
    pub const fn with_type(self, dt: DataType) -> Self {
        Self { vc: self.vc, dt }
    }
    /// Full virtual channel.
    #[must_use]
    pub const fn vc(self) -> u8 {
        self.vc
    }
    /// Selected data type.
    #[must_use]
    pub const fn dt(self) -> DataType {
        self.dt
    }
    /// Conventional data identifier with low two channel bits.
    #[must_use]
    pub const fn di(self) -> u8 {
        ((self.vc & 3) << 6) | self.dt.bits()
    }
    /// Higher channel bits.
    #[must_use]
    pub const fn extension(self) -> u8 {
        self.vc >> 2
    }
}
