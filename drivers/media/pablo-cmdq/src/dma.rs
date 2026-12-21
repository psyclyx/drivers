//! Pablo YUV reader and writer fields.
//!
//! Offsets are relative to a channel's enable register. Each IP owns
//! channel placement, supported fields, packing and plane restrictions.
//! See Samsung `is-hw-common-dma.h`, `pablo-hw-reg-gdc-v1100.h` and
//! `is-sfr-mcsc-v11_0.h`.
use crate::{
    Invalid, Result, Sink,
    wire::{self, Addressing},
};
use hw::{BusAddr, Reg};

hw::regs! {
    /// One Pablo common DMA channel, relative offsets.
    pub map DMA {
        /// Reader or writer enable.
        ENABLE: u32 = 0x000, unordered;
        /// Compression mode and block alignment.
        COMP_CONTROL: u32 = 0x004, unordered;
        /// Sample format and plane order.
        DATA_FORMAT: u32 = 0x010, unordered;
        /// Writer luma-only switch.
        MONO_MODE: u32 = 0x014, unordered;
        /// Quality or 32-byte units, selected by IP revision.
        COMP_LOSSY: u32 = 0x018, unordered;
        /// Full width.
        WIDTH: u32 = 0x020, unordered;
        /// Plane or frame height.
        HEIGHT: u32 = 0x024, unordered;
        /// Main data pitch, bytes.
        IMG_STRIDE: u32 = 0x028, array(3,4), unordered;
        /// Side data pitch, bytes.
        HEADER_STRIDE: u32 = 0x034, array(2,4), unordered;
        /// Virtual link enable.
        VOTF_EN: u32 = 0x03c, unordered;
        /// Maximum outstanding requests.
        MAX_MO: u32 = 0x040, unordered;
        /// AXI transaction attributes.
        BUSINFO: u32 = 0x04c, unordered;
        /// Three plane banks of sixteen words.
        IMG_BASE_ADDR: u32 = 0x050, array(48,4), unordered;
        /// Two side data banks of sixteen words.
        HEADER_BASE_ADDR: u32 = 0x110, array(32,4), unordered;
    }
}

/// Common `DMA_FMT_YUV` codes. Unsupported codes depend on the channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Yuv {
    /// Packed 8-bit YUYV.
    Yuyv = 0,
    /// Packed 8-bit YVYU.
    Yvyu = 1,
    /// Packed 8-bit UYVY.
    Uyvy = 2,
    /// Packed 8-bit VYUY.
    Vyuy = 3,
    /// 8-bit 4:2:2 UV.
    Nv16 = 4,
    /// 8-bit 4:2:2 VU.
    Nv61 = 5,
    /// Planar 8-bit 4:2:2.
    Yuv422 = 6,
    /// 8-bit 4:2:0 UV.
    Nv12 = 7,
    /// 8-bit 4:2:0 VU.
    Nv21 = 8,
    /// Planar 8-bit 4:2:0.
    Yuv420 = 9,
    /// 10-bit in 16-bit words 4:2:2 UV.
    P210 = 16,
    /// 10-bit in 16-bit words 4:2:2 VU.
    P210Vu = 17,
    /// 8 + 2 bits 4:2:2 UV.
    Nv16Split10 = 18,
    /// 8 + 2 bits 4:2:2 VU.
    Nv61Split10 = 19,
    /// Packed 10-bit 4:2:2 UV.
    Nv16Packed10 = 20,
    /// Packed 10-bit 4:2:2 VU.
    Nv61Packed10 = 21,
    /// 10-bit in 16-bit words 4:2:0 UV.
    P010 = 32,
    /// 10-bit in 16-bit words 4:2:0 VU.
    P010Vu = 33,
    /// 8 + 2 bits 4:2:0 UV.
    Nv12Split10 = 34,
    /// 8 + 2 bits 4:2:0 VU.
    Nv21Split10 = 35,
    /// Packed 10-bit 4:2:0 UV.
    Nv12Packed10 = 36,
    /// Packed 10-bit 4:2:0 VU.
    Nv21Packed10 = 37,
    /// 8-bit 4:4:4 1P.
    Yuv444 = 48,
    /// 8-bit 4:4:4 3P.
    Yuv444Planar = 49,
    /// Packed 10-bit 4:4:4 1P.
    Yuv444Packed10 = 50,
    /// Packed 10-bit 4:4:4 3P.
    Yuv444PlanarPacked10 = 51,
    /// Word-aligned 4:4:4 1P.
    Yuv444Unpacked = 52,
    /// Word-aligned 4:4:4 3P.
    Yuv444PlanarUnpacked = 53,
}
impl Yuv {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Yuyv,
            1 => Self::Yvyu,
            2 => Self::Uyvy,
            3 => Self::Vyuy,
            4 => Self::Nv16,
            5 => Self::Nv61,
            6 => Self::Yuv422,
            7 => Self::Nv12,
            8 => Self::Nv21,
            9 => Self::Yuv420,
            16 => Self::P210,
            17 => Self::P210Vu,
            18 => Self::Nv16Split10,
            19 => Self::Nv61Split10,
            20 => Self::Nv16Packed10,
            21 => Self::Nv61Packed10,
            32 => Self::P010,
            33 => Self::P010Vu,
            34 => Self::Nv12Split10,
            35 => Self::Nv21Split10,
            36 => Self::Nv12Packed10,
            37 => Self::Nv21Packed10,
            48 => Self::Yuv444,
            49 => Self::Yuv444Planar,
            50 => Self::Yuv444Packed10,
            51 => Self::Yuv444PlanarPacked10,
            52 => Self::Yuv444Unpacked,
            53 => Self::Yuv444PlanarUnpacked,
            _ => return None,
        })
    }
    /// Value in the YUV field of `DATA_FORMAT`.
    #[inline]
    #[must_use]
    pub const fn field(self) -> u32 {
        (self as u32) << 8
    }
    /// Luma samples per chroma sample on the horizontal axis.
    #[inline]
    #[must_use]
    pub const fn horizontal(self) -> u32 {
        if self as u32 >= 48 { 1 } else { 2 }
    }
    /// Luma samples per chroma sample on the vertical axis.
    #[inline]
    #[must_use]
    pub const fn vertical(self) -> u32 {
        if matches!(self as u32,7..=9|32..=37) {
            2
        } else {
            1
        }
    }
}

/// A checked channel window. The image address width can differ from
/// the C-loader address width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    base: Reg<u32>,
    addressing: Addressing,
}
impl Channel {
    /// Validate the complete address bank against the IP register aperture.
    #[inline]
    pub fn new(base: Reg<u32>, addressing: Addressing) -> Result<Self> {
        wire::region(base.offset, 0x190 / 4)?;
        Ok(Self { base, addressing })
    }
    /// Register in this channel, relative to its enable.
    #[inline]
    pub fn reg(self, relative: Reg<u32>) -> Result<Reg<u32>> {
        if relative.offset >= 0x190 || !relative.offset.is_multiple_of(4) {
            return Err(Invalid::Register(relative.offset).into());
        }
        Ok(Reg::new(self.base.offset + relative.offset))
    }
    /// Add a channel-local register to a command image.
    #[inline]
    pub fn write(self, out: &mut impl Sink, relative: Reg<u32>, value: u32) -> Result<()> {
        out.write(self.reg(relative)?, value)
    }
    /// Program one image pointer. Slots and planes are zero-based.
    #[inline]
    pub fn image(self, out: &mut impl Sink, plane: u8, slot: u8, address: BusAddr) -> Result<()> {
        self.pointer(out, false, plane, slot, address)
    }
    /// Program one side-data pointer. Slots and planes are zero-based.
    #[inline]
    pub fn header(self, out: &mut impl Sink, plane: u8, slot: u8, address: BusAddr) -> Result<()> {
        self.pointer(out, true, plane, slot, address)
    }
    #[inline]
    fn pointer(
        self,
        out: &mut impl Sink,
        header: bool,
        plane: u8,
        slot: u8,
        address: BusAddr,
    ) -> Result<()> {
        let ((reg, value), lower) = self.fields(header, plane, slot, address)?;
        out.write(reg, value)?;
        if let Some((reg, value)) = lower {
            out.write(reg, value)?;
        }
        Ok(())
    }
    // Unlike C-loader pointer fields, image registers preserve low bits
    // and must be clearable to zero between shots.
    pub(super) fn fields(
        self,
        header: bool,
        plane: u8,
        slot: u8,
        address: BusAddr,
    ) -> Result<(Word, Option<Word>)> {
        let wide = self.addressing == Addressing::Bits36;
        if plane >= if header { 2 } else { 3 } || slot >= if wide { 8 } else { 16 } {
            return Err(Invalid::Count.into());
        }
        let offset = self.base.offset
            + if header { 0x110 } else { 0x50 }
            + usize::from(plane) * 64
            + usize::from(slot) * 4;
        let upper =
            u32::try_from(address.0 >> if wide { 4 } else { 0 }).map_err(|_| Invalid::Mapping)?;
        let lower = wide.then(|| {
            (
                Reg::new(offset + 32),
                u32::from(address.0.to_le_bytes()[0]) & 15,
            )
        });
        Ok(((Reg::new(offset), upper), lower))
    }
}
type Word = (Reg<u32>, u32);
