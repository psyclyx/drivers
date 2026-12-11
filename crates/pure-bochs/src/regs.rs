//! The register map: the DISPI (VBE "display interface") index registers
//! with Linux's `VBE_DISPI_*` names (`drivers/gpu/drm/tiny/bochs.c`), the
//! layout of QEMU's MMIO BAR (`include/hw/display/bochs-vbe.h`), the QEMU
//! extended registers, and the three VGA ports blanking uses
//! (`include/video/vga.h`).
//!
//! The DISPI registers are 16-bit and indexed. Over I/O ports the index is
//! written to [`VBE_DISPI_IOPORT_INDEX`] and the value moved through
//! [`VBE_DISPI_IOPORT_DATA`]; in the MMIO BAR register `i` is the 16-bit
//! word at [`PCI_VGA_BOCHS_OFFSET`]` + 2 * i`.

/// I/O port the DISPI index is written to.
pub const VBE_DISPI_IOPORT_INDEX: u16 = 0x01ce;
/// I/O port the DISPI value is read or written through.
pub const VBE_DISPI_IOPORT_DATA: u16 = 0x01cf;

/// `VBE_DISPI_INDEX_ID`: interface version (`0xB0C0..=0xB0C5`).
pub const VBE_DISPI_INDEX_ID: u16 = 0x0;
/// `VBE_DISPI_INDEX_XRES`: visible width in pixels.
pub const VBE_DISPI_INDEX_XRES: u16 = 0x1;
/// `VBE_DISPI_INDEX_YRES`: visible height in lines.
pub const VBE_DISPI_INDEX_YRES: u16 = 0x2;
/// `VBE_DISPI_INDEX_BPP`: bits per pixel.
pub const VBE_DISPI_INDEX_BPP: u16 = 0x3;
/// `VBE_DISPI_INDEX_ENABLE`: [`Enable`] bits.
pub const VBE_DISPI_INDEX_ENABLE: u16 = 0x4;
/// `VBE_DISPI_INDEX_BANK`: the 64 KiB bank at `0xA0000` (unused with the
/// linear framebuffer).
pub const VBE_DISPI_INDEX_BANK: u16 = 0x5;
/// `VBE_DISPI_INDEX_VIRT_WIDTH`: line length in pixels (the stride).
pub const VBE_DISPI_INDEX_VIRT_WIDTH: u16 = 0x6;
/// `VBE_DISPI_INDEX_VIRT_HEIGHT`: lines of VRAM addressable at that width.
pub const VBE_DISPI_INDEX_VIRT_HEIGHT: u16 = 0x7;
/// `VBE_DISPI_INDEX_X_OFFSET`: first visible pixel of a line (panning).
pub const VBE_DISPI_INDEX_X_OFFSET: u16 = 0x8;
/// `VBE_DISPI_INDEX_Y_OFFSET`: first visible line (panning, page flip).
pub const VBE_DISPI_INDEX_Y_OFFSET: u16 = 0x9;
/// `VBE_DISPI_INDEX_VIDEO_MEMORY_64K`: VRAM size in 64 KiB units.
pub const VBE_DISPI_INDEX_VIDEO_MEMORY_64K: u16 = 0xa;
/// One past the last index.
pub const VBE_DISPI_INDEX_NB: u16 = 0xb;

/// `VBE_DISPI_ID0`: the oldest interface; `bochs_hw_init` accepts any
/// `ID & 0xfff0 == ID0`.
pub const VBE_DISPI_ID0: u16 = 0xb0c0;
/// `VBE_DISPI_ID5`: what QEMU reports (`VIRT_HEIGHT`, 32 bpp, `GETCAPS`).
pub const VBE_DISPI_ID5: u16 = 0xb0c5;
/// The bits of `ID` that must match [`VBE_DISPI_ID0`].
pub const VBE_DISPI_ID_MASK: u16 = 0xfff0;

pure_hw::bitfield! {
    /// `VBE_DISPI_INDEX_ENABLE`.
    pub struct Enable(u16) {
        /// `VBE_DISPI_ENABLED`: the DISPI mode drives the display.
        ENABLED: [0],
        /// `VBE_DISPI_GETCAPS`: `XRES`/`YRES`/`BPP` read their maxima.
        GETCAPS: [1],
        /// `VBE_DISPI_8BIT_DAC`.
        DAC_8BIT: [5],
        /// `VBE_DISPI_LFB_ENABLED`: the linear framebuffer in BAR0.
        LFB_ENABLED: [6],
        /// `VBE_DISPI_NOCLEARMEM`: keep VRAM when enabling.
        NOCLEARMEM: [7],
    }
}

impl Enable {
    /// `VBE_DISPI_DISABLED`.
    pub const DISABLED: Self = Self(0);
    /// `VBE_DISPI_ENABLED | VBE_DISPI_LFB_ENABLED`: what `bochs_hw_setmode`
    /// writes last.
    pub const LFB: Self = Self(0x41);
}

// ---------------------------------------------------------------------------
// The MMIO BAR (BAR2) of QEMU's `VGA`, `secondary-vga` and `bochs-display`.
// ---------------------------------------------------------------------------

/// Bytes of EDID at the start of the BAR (`bochs_get_edid_block`'s
/// "vga register offset" bound).
pub const PCI_VGA_EDID_SIZE: usize = 0x400;
/// `PCI_VGA_IOPORT_OFFSET`: VGA ports `0x3c0..=0x3df` as bytes.
pub const PCI_VGA_IOPORT_OFFSET: usize = 0x400;
/// First VGA port the MMIO window maps.
pub const VGA_PORT_FIRST: u16 = 0x3c0;
/// Last VGA port the MMIO window maps.
pub const VGA_PORT_LAST: u16 = 0x3df;
/// `PCI_VGA_BOCHS_OFFSET`: the DISPI registers as 16-bit words.
pub const PCI_VGA_BOCHS_OFFSET: usize = 0x500;
/// `PCI_VGA_QEXT_OFFSET`: QEMU's extended registers.
pub const PCI_VGA_QEXT_OFFSET: usize = 0x600;
/// `PCI_VGA_QEXT_REG_SIZE`: the size of the extended register block.
pub const PCI_VGA_QEXT_REG_SIZE: usize = 0x0;
/// `PCI_VGA_QEXT_REG_BYTEORDER`: framebuffer byte order.
pub const PCI_VGA_QEXT_REG_BYTEORDER: usize = 0x4;
/// `PCI_VGA_QEXT_LITTLE_ENDIAN` (`bochs_hw_set_little_endian`).
pub const PCI_VGA_QEXT_LITTLE_ENDIAN: u32 = 0x1e1e_1e1e;
/// `PCI_VGA_QEXT_BIG_ENDIAN` (`bochs_hw_set_big_endian`).
pub const PCI_VGA_QEXT_BIG_ENDIAN: u32 = 0xbebe_bebe;
/// `PCI_VGA_MMIO_SIZE`.
pub const PCI_VGA_MMIO_SIZE: usize = 0x1000;

/// Byte offset of DISPI register `index` in the MMIO BAR
/// (`0x500 + (reg << 1)`).
#[inline]
#[must_use]
pub const fn dispi_offset(index: u16) -> usize {
    PCI_VGA_BOCHS_OFFSET + ((index as usize) << 1)
}

/// Byte offset of VGA port `port` in the MMIO BAR (`port - 0x3c0 +
/// 0x400`), `None` outside `0x3c0..=0x3df` (where `bochs_vga_writeb`
/// warns and does nothing).
#[inline]
#[must_use]
pub const fn vga_offset(port: u16) -> Option<usize> {
    if port < VGA_PORT_FIRST || port > VGA_PORT_LAST {
        return None;
    }
    Some((port - VGA_PORT_FIRST) as usize + PCI_VGA_IOPORT_OFFSET)
}

// ---------------------------------------------------------------------------
// VGA (include/video/vga.h)
// ---------------------------------------------------------------------------

/// `VGA_ATT_W`: attribute controller index/data write.
pub const VGA_ATT_W: u16 = 0x3c0;
/// `VGA_MIS_W`: miscellaneous output write.
pub const VGA_MIS_W: u16 = 0x3c2;
/// `VGA_MIS_R`: miscellaneous output read.
pub const VGA_MIS_R: u16 = 0x3cc;
/// `VGA_IS1_RC`: input status 1 (colour); reading it resets the attribute
/// controller's index/data flip-flop.
pub const VGA_IS1_RC: u16 = 0x3da;
/// `VGA_MIS_COLOR`: colour emulation (CRTC and `IS1` at `0x3dx`).
pub const VGA_MIS_COLOR: u8 = 0x01;
/// `VGA_AR_ENABLE_DISPLAY` (`0x20`): the palette address source bit; with
/// it clear the attribute controller blanks the screen.
pub const VGA_AR_ENABLE_DISPLAY: u8 = 0x20;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_matches_bochs_vbe_h() {
        assert_eq!(dispi_offset(VBE_DISPI_INDEX_ID), 0x500);
        assert_eq!(dispi_offset(VBE_DISPI_INDEX_VIDEO_MEMORY_64K), 0x514);
        assert!(dispi_offset(VBE_DISPI_INDEX_NB) <= PCI_VGA_QEXT_OFFSET);
        assert_eq!(vga_offset(VGA_ATT_W), Some(0x400));
        assert_eq!(vga_offset(VGA_IS1_RC), Some(0x41a));
        assert_eq!(vga_offset(0x3bf), None);
        assert_eq!(vga_offset(0x3e0), None);
        assert_eq!(Enable::LFB.0, 0x41);
        assert!(Enable::LFB.is_set(Enable::ENABLED) && Enable::LFB.is_set(Enable::LFB_ENABLED));
    }
}
