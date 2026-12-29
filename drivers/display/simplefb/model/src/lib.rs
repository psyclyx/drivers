//! # halos-simplefb-model
//!
//! Firmware that leaves a framebuffer behind, implementing
//! [`sim::Device`] over the framebuffer memory. Written from the UEFI
//! specification (§12.9 `EFI_GRAPHICS_OUTPUT_MODE_INFORMATION`), the
//! boot protocol's `struct screen_info` layout
//! (`Documentation/arch/x86/zero-page.rst`) and the `simple-framebuffer`
//! device-tree binding, not from the driver:
//!
//! * a linear framebuffer of a configured mode, format and stride in
//!   memory the test (or the device interface) reads and writes;
//! * the three ways firmware describes it: a GOP mode (pixel format
//!   `RGB`/`BGR`/`BitMask`), a `screen_info` record as the EFI stub or a
//!   VESA BIOS writes it, and `simple-framebuffer` properties;
//! * [`FirmwareFb::scanout`]: what the panel shows, decoded with the
//!   format's channel layout;
//! * fault injection: the description lies (zero width, a stride shorter
//!   than a line, less memory than the mode needs, no base, text mode), and
//!   `vanish()` (the memory reads all ones, the descriptions say "no
//!   display").

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use fb::Format;
use sim::{Ctx, Device, Presence, Width};
use simplefb::wire::formats::by_format;

/// How firmware hands the framebuffer over.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Firmware {
    /// UEFI GOP (`screen_info` type `0x70`).
    Efi,
    /// VESA BIOS extensions (`screen_info` type `0x23`, size in 64 KiB).
    Vesa,
    /// A device-tree `simple-framebuffer` node.
    DeviceTree,
}

/// What the firmware set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// The handoff.
    pub firmware: Firmware,
    /// Pixels per line.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// Bytes per line.
    pub stride: u32,
    /// Pixel layout.
    pub format: Format,
    /// Physical base address.
    pub base: u64,
    /// Bytes of framebuffer memory (all of VRAM, as firmware reports it).
    pub vram: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            firmware: Firmware::Efi,
            width: 1024,
            height: 768,
            stride: 4096,
            format: Format::Xrgb8888,
            base: 0x8000_0000,
            vram: 4 << 20,
        }
    }
}

/// Lies the firmware can tell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Report a width of zero.
    ZeroWidth,
    /// Report this stride instead of the real one.
    Stride(u32),
    /// Report this much memory.
    Memory(u64),
    /// Report base address zero.
    NoBase,
    /// `screen_info` says 80x25 colour text.
    TextMode,
}

/// The properties of a `simple-framebuffer` device-tree node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DtNode {
    /// `width`.
    pub width: u32,
    /// `height`.
    pub height: u32,
    /// `stride`.
    pub stride: u32,
    /// `format`.
    pub format: &'static str,
    /// `reg = <base size>`.
    pub reg: (u64, u64),
}

/// The firmware framebuffer.
#[derive(Debug, Clone)]
pub struct FirmwareFb {
    cfg: ModelConfig,
    mem: Vec<u8>,
    faults: Vec<Fault>,
    presence: Presence,
}

/// `EFI_GRAPHICS_PIXEL_FORMAT` values.
const PIXEL_RGB: u32 = 0;
const PIXEL_BGR: u32 = 1;
const PIXEL_BIT_MASK: u32 = 2;

impl FirmwareFb {
    /// Firmware with `cfg` set up and a black screen.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            mem: vec![0; cfg.vram],
            faults: Vec::new(),
            presence: Presence::new(cfg.vram),
            cfg,
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Make the descriptions lie.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// The display goes away.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// The framebuffer memory.
    #[must_use]
    pub fn memory(&self) -> &[u8] {
        &self.mem
    }
    /// The framebuffer memory, as the OS maps it.
    pub fn memory_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }

    fn width(&self) -> u32 {
        if self.faults.contains(&Fault::ZeroWidth) {
            0
        } else {
            self.cfg.width
        }
    }
    fn stride(&self) -> u32 {
        self.faults
            .iter()
            .find_map(|f| match f {
                Fault::Stride(s) => Some(*s),
                _ => None,
            })
            .unwrap_or(self.cfg.stride)
    }
    fn reported_size(&self) -> u64 {
        self.faults
            .iter()
            .find_map(|f| match f {
                Fault::Memory(s) => Some(*s),
                _ => None,
            })
            .unwrap_or(self.cfg.vram as u64)
    }
    fn base(&self) -> u64 {
        if self.faults.contains(&Fault::NoBase) {
            0
        } else {
            self.cfg.base
        }
    }

    /// The GOP mode as `(EFI_GRAPHICS_OUTPUT_MODE_INFORMATION bytes,
    /// FrameBufferBase, FrameBufferSize)`. 32-bit `XRGB`/`XBGR` use the
    /// `BGR`/`RGB` reserved-8-bit formats, everything else `BitMask`.
    #[must_use]
    pub fn gop(&self) -> ([u8; 36], u64, u64) {
        let info = self.cfg.format.info();
        let cpp = u32::from(info.cpp);
        let (pf, masks) = match self.cfg.format {
            Format::Xrgb8888 => (PIXEL_BGR, [0; 4]),
            Format::Xbgr8888 => (PIXEL_RGB, [0; 4]),
            _ => {
                let all = if cpp == 4 {
                    u32::MAX
                } else {
                    (1 << (8 * cpp)) - 1
                };
                let rgb = info.red.mask() | info.green.mask() | info.blue.mask();
                (
                    PIXEL_BIT_MASK,
                    [
                        info.red.mask(),
                        info.green.mask(),
                        info.blue.mask(),
                        all & !rgb,
                    ],
                )
            }
        };
        let mut b = [0u8; 36];
        let fields = [
            0,
            self.width(),
            self.cfg.height,
            pf,
            masks[0],
            masks[1],
            masks[2],
            masks[3],
            self.stride() / cpp,
        ];
        for (i, v) in fields.iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        (b, self.base(), self.reported_size())
    }

    /// The 64-byte `screen_info` firmware (or the EFI stub) leaves.
    #[must_use]
    pub fn screen_info(&self) -> [u8; 64] {
        let mut b = [0u8; 64];
        if !self.presence.is_present() {
            return b;
        }
        let info = self.cfg.format.info();
        let put16 =
            |b: &mut [u8; 64], o: usize, v: u16| b[o..o + 2].copy_from_slice(&v.to_le_bytes());
        let put32 =
            |b: &mut [u8; 64], o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        if self.faults.contains(&Fault::TextMode) {
            b[0x07] = 80; // orig_video_cols
            b[0x0e] = 25; // orig_video_lines
            b[0x0f] = 0x22; // VIDEO_TYPE_VGAC
            return b;
        }
        let (kind, size) = match self.cfg.firmware {
            Firmware::Vesa => (0x23, (self.reported_size() >> 16) as u32),
            _ => (0x70, self.reported_size() as u32),
        };
        b[0x0f] = kind;
        put16(&mut b, 0x12, self.width() as u16);
        put16(&mut b, 0x14, self.cfg.height as u16);
        put16(&mut b, 0x16, u16::from(info.cpp) * 8);
        put32(&mut b, 0x18, self.base() as u32);
        put32(&mut b, 0x1c, size);
        put16(&mut b, 0x24, self.stride() as u16);
        b[0x26] = info.red.len;
        b[0x27] = info.red.offset;
        b[0x28] = info.green.len;
        b[0x29] = info.green.offset;
        b[0x2a] = info.blue.len;
        b[0x2b] = info.blue.offset;
        let filler = info.filler_mask();
        if filler != 0 {
            b[0x2c] = filler.count_ones() as u8;
            b[0x2d] = filler.trailing_zeros() as u8;
        }
        put16(&mut b, 0x32, 1);
        let mut caps = 1u32; // VIDEO_CAPABILITY_SKIP_QUIRKS
        let hi = (self.base() >> 32) as u32;
        if hi != 0 {
            caps |= 2; // VIDEO_CAPABILITY_64BIT_BASE
            put32(&mut b, 0x3a, hi);
        }
        put32(&mut b, 0x36, caps);
        b
    }

    /// The `simple-framebuffer` node; `None` for a format the binding
    /// cannot name.
    #[must_use]
    pub fn device_tree(&self) -> Option<DtNode> {
        let name = by_format(self.cfg.format)?.name;
        Some(DtNode {
            width: self.width(),
            height: self.cfg.height,
            stride: self.stride(),
            format: name,
            reg: (self.base(), self.reported_size()),
        })
    }

    /// What the panel shows: the real mode's pixels as `XRGB`, channels
    /// widened by bit replication.
    #[must_use]
    pub fn scanout(&self) -> Vec<u32> {
        let cpp = self.cfg.format.cpp();
        let mut out = Vec::with_capacity((self.cfg.width * self.cfg.height) as usize);
        for y in 0..self.cfg.height as usize {
            for x in 0..self.cfg.width as usize {
                let o = y * self.cfg.stride as usize + x * cpp;
                let mut raw = [0u8; 4];
                raw[..cpp].copy_from_slice(&self.mem[o..o + cpp]);
                let c = self
                    .cfg
                    .format
                    .unpack(u32::from_le_bytes(raw))
                    .unwrap_or_default();
                out.push(c.to_xrgb8888());
            }
        }
        out
    }
}

impl Device for FirmwareFb {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        let mut v = 0u64;
        for k in (0..width.bytes()).rev() {
            v = (v << 8) | u64::from(self.mem.get(offset + k).copied().unwrap_or(0xff));
        }
        v
    }

    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        for k in 0..width.bytes() {
            if let Some(b) = self.mem.get_mut(offset + k) {
                *b = (value >> (8 * k)) as u8;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn screen_info_layout() {
        let fw = FirmwareFb::new(ModelConfig::default());
        let b = fw.screen_info();
        assert_eq!(b[0x0f], 0x70);
        assert_eq!(u16::from_le_bytes([b[0x12], b[0x13]]), 1024);
        assert_eq!(u16::from_le_bytes([b[0x24], b[0x25]]), 4096);
        assert_eq!((b[0x26], b[0x27], b[0x2c], b[0x2d]), (8, 16, 8, 24));
        let (gop, base, _) = fw.gop();
        assert_eq!(
            u32::from_le_bytes(gop[12..16].try_into().unwrap()),
            PIXEL_BGR
        );
        assert_eq!(u32::from_le_bytes(gop[32..36].try_into().unwrap()), 1024);
        assert_eq!(base, 0x8000_0000);
    }
}
