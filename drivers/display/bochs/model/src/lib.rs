//! # halos-bochs-model
//!
//! A software DISPI display implementing [`sim::Device`], written
//! from QEMU's `hw/display/vga.c` (`vbe_ioport_read_data`,
//! `vbe_ioport_write_data`, `vbe_fixup_regs`), `vga-pci.c` /
//! `bochs-display.c` (the MMIO BAR, the extended registers) and
//! `edid-generate.c` (an EDID block with a preferred timing), not from the
//! driver:
//!
//! * the eleven DISPI registers, with QEMU's write semantics: `ID` accepts
//!   only `0xB0C0..=0xB0C5`; enabling sets `VIRT_WIDTH = XRES`, zeroes the
//!   offsets and clears VRAM unless `NOCLEARMEM`; every write re-runs the
//!   fix-ups (depth to a supported value, widths to multiples of 8, the
//!   virtual height to what VRAM holds, offsets pulled back inside VRAM);
//!   `GETCAPS` reads the maxima; `VIDEO_MEMORY_64K` reads VRAM / 64 KiB;
//! * VRAM the test reads and writes directly, and the scanout the
//!   registers select ([`BochsModel::scanout`]) in the byte order the
//!   extension register selects;
//! * the VGA attribute controller's index/data flip-flop, the misc output
//!   colour bit that moves `IS1` between `0x3ba` and `0x3da`, and the
//!   display-enable bit blanking reads ([`BochsModel::blanked`]);
//! * the two register interfaces: the MMIO BAR (EDID at 0, VGA at
//!   `0x400`, DISPI at `0x500`, extensions at `0x600`) or the I/O port
//!   space (`0x1ce`/`0x1cf`, the VGA ports), offsets being port numbers;
//! * fault injection: a wrong `ID`, a `VIDEO_MEMORY_64K` that disagrees
//!   with the BAR, a device that ignores DISPI writes, a vanished device.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use bochs::regs::{
    Enable, PCI_VGA_BOCHS_OFFSET, PCI_VGA_EDID_SIZE, PCI_VGA_IOPORT_OFFSET, PCI_VGA_MMIO_SIZE,
    PCI_VGA_QEXT_BIG_ENDIAN, PCI_VGA_QEXT_LITTLE_ENDIAN, PCI_VGA_QEXT_OFFSET,
    PCI_VGA_QEXT_REG_BYTEORDER, PCI_VGA_QEXT_REG_SIZE, VBE_DISPI_ID5, VBE_DISPI_INDEX_BANK,
    VBE_DISPI_INDEX_BPP, VBE_DISPI_INDEX_ENABLE, VBE_DISPI_INDEX_ID, VBE_DISPI_INDEX_NB,
    VBE_DISPI_INDEX_VIDEO_MEMORY_64K, VBE_DISPI_INDEX_VIRT_HEIGHT, VBE_DISPI_INDEX_VIRT_WIDTH,
    VBE_DISPI_INDEX_X_OFFSET, VBE_DISPI_INDEX_XRES, VBE_DISPI_INDEX_Y_OFFSET, VBE_DISPI_INDEX_YRES,
    VBE_DISPI_IOPORT_DATA, VBE_DISPI_IOPORT_INDEX, VGA_ATT_W, VGA_IS1_RC, VGA_MIS_R, VGA_MIS_W,
    VGA_PORT_FIRST,
};
use sim::{Ctx, Device, Presence, Width};

/// `VBE_DISPI_MAX_XRES` in QEMU.
pub const MAX_XRES: u16 = 16000;
/// `VBE_DISPI_MAX_YRES` in QEMU.
pub const MAX_YRES: u16 = 12000;
/// `VBE_DISPI_MAX_BPP`.
pub const MAX_BPP: u16 = 32;

/// Which register interface the model's offset space is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interface {
    /// The 4 KiB MMIO BAR.
    Mmio,
    /// The I/O port space: offset = port number.
    Ports,
}

/// What the model looks like at reset.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The register interface.
    pub interface: Interface,
    /// VRAM bytes (`vgamem_mb`; QEMU's default is 16 MiB).
    pub vram: usize,
    /// Has VGA ports (`VGA`: yes; `bochs-display`: no).
    pub vga: bool,
    /// Has the QEMU extended registers (PCI revision 2).
    pub qext: bool,
    /// EDID with this preferred `(width, height)`; `None` for no EDID
    /// (`edid=off`).
    pub edid: Option<(u16, u16)>,
    /// Extension blocks after the base EDID block.
    pub edid_extensions: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            interface: Interface::Mmio,
            vram: 16 << 20,
            vga: true,
            qext: true,
            edid: Some((1024, 768)),
            edid_extensions: 1,
        }
    }
}

impl ModelConfig {
    /// QEMU's `bochs-display`: MMIO only, no VGA.
    #[must_use]
    pub fn bochs_display() -> Self {
        Self {
            vga: false,
            ..Self::default()
        }
    }
    /// `-vga std` driven through the legacy I/O ports.
    #[must_use]
    pub fn vga_ports() -> Self {
        Self {
            interface: Interface::Ports,
            ..Self::default()
        }
    }
}

/// Faults a test can inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `ID` reads this value.
    Id(u16),
    /// `VIDEO_MEMORY_64K` reads this value (a BAR/VRAM mismatch).
    Memory64k(u16),
    /// DISPI writes are ignored (a wedged device).
    IgnoreWrites,
}

/// Counters a test can assert on.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// DISPI register writes.
    pub dispi_writes: u32,
    /// VRAM clears on enable.
    pub clears: u32,
}

/// One frame as the display shows it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// Width.
    pub width: u32,
    /// Height.
    pub height: u32,
    /// `XRGB` pixels, row-major, filler zeroed.
    pub pixels: Vec<u32>,
}

impl Frame {
    /// A simple, order-sensitive checksum (FNV-1a over the pixels'
    /// little-endian bytes), to compare against a QEMU `screendump`.
    #[must_use]
    pub fn checksum(&self) -> u64 {
        fnv1a(self.pixels.iter().flat_map(|p| p.to_le_bytes()))
    }
}

/// FNV-1a, 64-bit.
pub fn fnv1a(bytes: impl IntoIterator<Item = u8>) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// The device.
#[derive(Debug, Clone)]
pub struct BochsModel {
    cfg: ModelConfig,
    regs: [u16; VBE_DISPI_INDEX_NB as usize],
    index: u16,
    vram: Vec<u8>,
    misc: u8,
    ar_flip: bool,
    ar_index: u8,
    big_endian: bool,
    edid: Vec<u8>,
    line_offset: u32,
    start: u32,
    fault_id: Option<u16>,
    fault_mem: Option<u16>,
    frozen: bool,
    presence: Presence,
    stats: Stats,
}

impl BochsModel {
    /// A device as `cfg` describes, `ENABLE = 0`, display on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0u16; VBE_DISPI_INDEX_NB as usize];
        regs[VBE_DISPI_INDEX_ID as usize] = VBE_DISPI_ID5;
        let edid = cfg
            .edid
            .map(|(w, h)| generate_edid(w, h, cfg.edid_extensions))
            .unwrap_or_default();
        Self {
            vram: vec![0; cfg.vram],
            regs,
            index: 0,
            misc: 0,
            ar_flip: false,
            // The VGA BIOS leaves the display enabled.
            ar_index: 0x20,
            big_endian: false,
            edid,
            line_offset: 0,
            start: 0,
            fault_id: None,
            fault_mem: None,
            frozen: false,
            presence: Presence::new(match cfg.interface {
                Interface::Mmio => PCI_VGA_MMIO_SIZE,
                Interface::Ports => 0x1_0000,
            }),
            stats: Stats::default(),
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Id(v) => self.fault_id = Some(v),
            Fault::Memory64k(v) => self.fault_mem = Some(v),
            Fault::IgnoreWrites => self.frozen = true,
        }
    }
    /// Leave the bus: every read returns all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// DISPI register `i` as stored (not the `GETCAPS` view).
    #[must_use]
    pub fn dispi(&self, i: u16) -> u16 {
        self.regs.get(usize::from(i)).copied().unwrap_or(0)
    }
    /// VRAM.
    #[must_use]
    pub fn vram(&self) -> &[u8] {
        &self.vram
    }
    /// VRAM, to draw into.
    pub fn vram_mut(&mut self) -> &mut [u8] {
        &mut self.vram
    }
    /// The EDID bytes the BAR exposes.
    #[must_use]
    pub fn edid(&self) -> &[u8] {
        &self.edid
    }
    /// Is the framebuffer big-endian (extension register)?
    #[must_use]
    pub fn big_endian(&self) -> bool {
        self.big_endian
    }
    /// Is the VGA attribute controller blanking the screen? Always `false`
    /// without VGA.
    #[must_use]
    pub fn blanked(&self) -> bool {
        self.cfg.vga && self.ar_index & 0x20 == 0
    }
    /// Is the DISPI linear framebuffer mode on?
    #[must_use]
    pub fn enabled(&self) -> bool {
        let e = Enable(self.regs[VBE_DISPI_INDEX_ENABLE as usize]);
        e.is_set(Enable::ENABLED)
    }
    /// The byte offset scanout starts at and the line length
    /// (`vbe_start_addr * 4`, `vbe_line_offset`).
    #[must_use]
    pub fn scanout_base(&self) -> (u32, u32) {
        (self.start, self.line_offset)
    }

    /// What the display shows: `XRES` x `YRES` from the scanout base, at
    /// 32 bpp (other depths are not modelled: `None`), `None` when DISPI is
    /// off.
    #[must_use]
    pub fn scanout(&self) -> Option<Frame> {
        if !self.enabled() || self.regs[VBE_DISPI_INDEX_BPP as usize] != 32 {
            return None;
        }
        let width = u32::from(self.regs[VBE_DISPI_INDEX_XRES as usize]);
        let height = u32::from(self.regs[VBE_DISPI_INDEX_YRES as usize]);
        let mut pixels = Vec::with_capacity((width * height) as usize);
        for y in 0..height {
            let line = (self.start + y * self.line_offset) as usize;
            for x in 0..width as usize {
                let off = line + 4 * x;
                let bytes: [u8; 4] = self.vram.get(off..off + 4)?.try_into().ok()?;
                let v = if self.big_endian {
                    u32::from_be_bytes(bytes)
                } else {
                    u32::from_le_bytes(bytes)
                };
                pixels.push(v & 0x00ff_ffff);
            }
        }
        Some(Frame {
            width,
            height,
            pixels,
        })
    }

    // -----------------------------------------------------------------
    // DISPI
    // -----------------------------------------------------------------

    fn dispi_read(&self, index: u16) -> u16 {
        if index == VBE_DISPI_INDEX_VIDEO_MEMORY_64K {
            return self
                .fault_mem
                .unwrap_or((self.cfg.vram / (64 * 1024)) as u16);
        }
        if index == VBE_DISPI_INDEX_ID
            && let Some(id) = self.fault_id
        {
            return id;
        }
        let Some(&v) = self.regs.get(usize::from(index)) else {
            return 0;
        };
        if Enable(self.regs[VBE_DISPI_INDEX_ENABLE as usize]).is_set(Enable::GETCAPS) {
            match index {
                VBE_DISPI_INDEX_XRES => return MAX_XRES,
                VBE_DISPI_INDEX_YRES => return MAX_YRES,
                VBE_DISPI_INDEX_BPP => return MAX_BPP,
                _ => {}
            }
        }
        v
    }

    fn dispi_write(&mut self, index: u16, val: u16) {
        if self.frozen {
            return;
        }
        self.stats.dispi_writes += 1;
        let i = usize::from(index);
        match index {
            VBE_DISPI_INDEX_ID => {
                if (0xb0c0..=0xb0c5).contains(&val) {
                    self.regs[i] = val;
                }
            }
            VBE_DISPI_INDEX_XRES
            | VBE_DISPI_INDEX_YRES
            | VBE_DISPI_INDEX_BPP
            | VBE_DISPI_INDEX_VIRT_WIDTH
            | VBE_DISPI_INDEX_X_OFFSET
            | VBE_DISPI_INDEX_Y_OFFSET => {
                self.regs[i] = val;
                self.fixup();
            }
            VBE_DISPI_INDEX_BANK => self.regs[i] = val,
            VBE_DISPI_INDEX_ENABLE => {
                let was = Enable(self.regs[i]).is_set(Enable::ENABLED);
                let new = Enable(val);
                if new.is_set(Enable::ENABLED) && !was {
                    self.regs[VBE_DISPI_INDEX_VIRT_WIDTH as usize] =
                        self.regs[VBE_DISPI_INDEX_XRES as usize];
                    self.regs[VBE_DISPI_INDEX_VIRT_HEIGHT as usize] =
                        self.regs[VBE_DISPI_INDEX_YRES as usize];
                    self.regs[VBE_DISPI_INDEX_X_OFFSET as usize] = 0;
                    self.regs[VBE_DISPI_INDEX_Y_OFFSET as usize] = 0;
                    self.regs[i] |= 1;
                    self.fixup();
                    if !new.is_set(Enable::NOCLEARMEM) {
                        let n = (usize::from(self.regs[VBE_DISPI_INDEX_YRES as usize])
                            * self.line_offset as usize)
                            .min(self.vram.len());
                        self.vram[..n].fill(0);
                        self.stats.clears += 1;
                    }
                }
                self.regs[i] = val;
            }
            // VIRT_HEIGHT and VIDEO_MEMORY_64K are computed, not written.
            _ => {}
        }
    }

    /// `vbe_fixup_regs()`: bring the registers back to something the
    /// device can scan out, and recompute the line length and start.
    fn fixup(&mut self) {
        if !self.enabled() {
            return;
        }
        let r = &mut self.regs;
        let bits: u32 = match r[VBE_DISPI_INDEX_BPP as usize] {
            4 | 8 | 16 | 24 | 32 => u32::from(r[VBE_DISPI_INDEX_BPP as usize]),
            15 => 16,
            _ => {
                r[VBE_DISPI_INDEX_BPP as usize] = 8;
                8
            }
        };
        let xres = &mut r[VBE_DISPI_INDEX_XRES as usize];
        *xres &= !7;
        if *xres == 0 {
            *xres = 8;
        }
        *xres = (*xres).min(MAX_XRES);
        let xres = *xres;
        let vw = &mut r[VBE_DISPI_INDEX_VIRT_WIDTH as usize];
        *vw &= !7;
        *vw = (*vw).clamp(xres, MAX_XRES);
        let linelength = u32::from(*vw) * bits / 8;
        let maxy = (self.vram.len() as u32 / linelength).min(u32::from(u16::MAX)) as u16;
        let yres = &mut r[VBE_DISPI_INDEX_YRES as usize];
        if *yres == 0 {
            *yres = 1;
        }
        *yres = (*yres).min(MAX_YRES).min(maxy);
        let yres = u32::from(*yres);
        r[VBE_DISPI_INDEX_X_OFFSET as usize] = r[VBE_DISPI_INDEX_X_OFFSET as usize].min(MAX_XRES);
        r[VBE_DISPI_INDEX_Y_OFFSET as usize] = r[VBE_DISPI_INDEX_Y_OFFSET as usize].min(MAX_YRES);
        let size = self.vram.len() as u32;
        let mut offset = u32::from(r[VBE_DISPI_INDEX_X_OFFSET as usize]) * bits / 8
            + u32::from(r[VBE_DISPI_INDEX_Y_OFFSET as usize]) * linelength;
        if offset + yres * linelength > size {
            r[VBE_DISPI_INDEX_Y_OFFSET as usize] = 0;
            offset = u32::from(r[VBE_DISPI_INDEX_X_OFFSET as usize]) * bits / 8;
            if offset + yres * linelength > size {
                r[VBE_DISPI_INDEX_X_OFFSET as usize] = 0;
                offset = 0;
            }
        }
        r[VBE_DISPI_INDEX_VIRT_HEIGHT as usize] = maxy;
        self.line_offset = linelength;
        self.start = offset & !3;
    }

    // -----------------------------------------------------------------
    // VGA
    // -----------------------------------------------------------------

    fn vga_read(&mut self, port: u16) -> u8 {
        if !self.cfg.vga {
            return 0;
        }
        match port {
            VGA_MIS_R => self.misc,
            // VGA_ATT_R and VGA_IS1_RM: ports the driver never touches.
            0x3c1 => self.ar_index,
            // IS1 answers where the misc colour bit puts it, else open bus.
            VGA_IS1_RC if self.misc & 1 != 0 => {
                self.ar_flip = false;
                0
            }
            0x3ba if self.misc & 1 == 0 => {
                self.ar_flip = false;
                0
            }
            _ => 0xff,
        }
    }

    fn vga_write(&mut self, port: u16, v: u8) {
        if !self.cfg.vga {
            return;
        }
        match port {
            VGA_MIS_W => self.misc = v,
            VGA_ATT_W => {
                if !self.ar_flip {
                    self.ar_index = v & 0x3f;
                }
                self.ar_flip = !self.ar_flip;
            }
            _ => {}
        }
    }

    // -----------------------------------------------------------------
    // Byte-level views of the two interfaces
    // -----------------------------------------------------------------

    fn mmio_read_one(&mut self, offset: usize, width: Width) -> u64 {
        let n = width.bytes();
        if offset < PCI_VGA_EDID_SIZE {
            let mut v = 0u64;
            for k in (0..n).rev() {
                v = (v << 8) | u64::from(self.edid.get(offset + k).copied().unwrap_or(0));
            }
            return v;
        }
        if (PCI_VGA_IOPORT_OFFSET..PCI_VGA_IOPORT_OFFSET + 0x20).contains(&offset) {
            let port = VGA_PORT_FIRST + (offset - PCI_VGA_IOPORT_OFFSET) as u16;
            let mut v = 0u64;
            for k in (0..n as u16).rev() {
                v = (v << 8) | u64::from(self.vga_read(port + k));
            }
            return v;
        }
        if (PCI_VGA_BOCHS_OFFSET..PCI_VGA_QEXT_OFFSET).contains(&offset) {
            let rel = offset - PCI_VGA_BOCHS_OFFSET;
            let idx = (rel / 2) as u16;
            let lo = u64::from(self.dispi_read(idx));
            let v = if width == Width::W32 || width == Width::W64 {
                lo | (u64::from(self.dispi_read(idx + 1)) << 16)
            } else {
                lo
            };
            return (v >> ((rel & 1) * 8)) & width.mask();
        }
        if self.cfg.qext && (PCI_VGA_QEXT_OFFSET..PCI_VGA_QEXT_OFFSET + 8).contains(&offset) {
            let v = match offset - PCI_VGA_QEXT_OFFSET {
                PCI_VGA_QEXT_REG_SIZE => 8,
                PCI_VGA_QEXT_REG_BYTEORDER => {
                    if self.big_endian {
                        PCI_VGA_QEXT_BIG_ENDIAN
                    } else {
                        PCI_VGA_QEXT_LITTLE_ENDIAN
                    }
                }
                _ => 0,
            };
            return u64::from(v) & width.mask();
        }
        0
    }

    fn mmio_write_one(&mut self, offset: usize, width: Width, value: u64) {
        if (PCI_VGA_IOPORT_OFFSET..PCI_VGA_IOPORT_OFFSET + 0x20).contains(&offset) {
            let port = VGA_PORT_FIRST + (offset - PCI_VGA_IOPORT_OFFSET) as u16;
            for k in 0..width.bytes() as u16 {
                self.vga_write(port + k, (value >> (8 * k)) as u8);
            }
        } else if (PCI_VGA_BOCHS_OFFSET..PCI_VGA_QEXT_OFFSET).contains(&offset) {
            let idx = ((offset - PCI_VGA_BOCHS_OFFSET) / 2) as u16;
            match width {
                Width::W8 => {
                    // A narrow write merges into the word.
                    let shift = (offset & 1) * 8;
                    let cur = self.dispi_read(idx);
                    let v = (cur & !(0xff << shift)) | (((value as u16) & 0xff) << shift);
                    self.dispi_write(idx, v);
                }
                Width::W16 => self.dispi_write(idx, value as u16),
                Width::W32 | Width::W64 => {
                    self.dispi_write(idx, value as u16);
                    self.dispi_write(idx + 1, (value >> 16) as u16);
                }
            }
        } else if self.cfg.qext && offset == PCI_VGA_QEXT_OFFSET + PCI_VGA_QEXT_REG_BYTEORDER {
            match value as u32 {
                PCI_VGA_QEXT_BIG_ENDIAN => self.big_endian = true,
                PCI_VGA_QEXT_LITTLE_ENDIAN => self.big_endian = false,
                _ => {}
            }
        }
    }

    fn port_read(&mut self, port: usize, width: Width) -> u64 {
        match port as u16 {
            VBE_DISPI_IOPORT_INDEX => u64::from(self.index),
            VBE_DISPI_IOPORT_DATA => u64::from(self.dispi_read(self.index)) & width.mask(),
            p @ 0x3b0..=0x3df => u64::from(self.vga_read(p)),
            _ => width.mask(),
        }
    }

    fn port_write(&mut self, port: usize, value: u64) {
        match port as u16 {
            VBE_DISPI_IOPORT_INDEX => self.index = value as u16,
            VBE_DISPI_IOPORT_DATA => self.dispi_write(self.index, value as u16),
            p @ 0x3b0..=0x3df => self.vga_write(p, value as u8),
            _ => {}
        }
    }
}

impl Device for BochsModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        match self.cfg.interface {
            Interface::Mmio => self.mmio_read_one(offset, width),
            Interface::Ports => self.port_read(offset, width),
        }
    }

    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        match self.cfg.interface {
            Interface::Mmio => self.mmio_write_one(offset, width, value),
            Interface::Ports => self.port_write(offset, value),
        }
    }
}

/// An EDID like `qemu_edid_generate()`'s: version 1.4, manufacturer
/// `RHT`, a detailed timing for `width` x `height` at 60 Hz with fixed
/// blanking as the first (preferred) descriptor, the monitor name
/// "QEMU Monitor", a range-limits descriptor, `extensions` empty CTA
/// blocks after it. Encoded here independently of `fb::edid`.
#[must_use]
pub fn generate_edid(width: u16, height: u16, extensions: u8) -> Vec<u8> {
    let mut e = vec![0u8; 128 * (1 + usize::from(extensions))];
    e[..8].copy_from_slice(&[0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0]);
    // 'R' 'H' 'T' as 5-bit letters, big-endian.
    let mfg: u16 =
        ((u16::from(b'R' - b'@')) << 10) | ((u16::from(b'H' - b'@')) << 5) | u16::from(b'T' - b'@');
    e[8..10].copy_from_slice(&mfg.to_be_bytes());
    e[10..12].copy_from_slice(&0x1234u16.to_le_bytes());
    e[0x10] = 42;
    e[0x11] = (2014 - 1990) as u8;
    e[0x12] = 1;
    e[0x13] = 4;
    e[0x14] = 0xa5; // digital, 8 bits per colour, DisplayPort
    e[0x15] = 40;
    e[0x16] = 30;
    e[0x17] = 120; // gamma 2.2
    e[0x18] = 0x06; // sRGB, preferred timing is native
    for i in 0..8 {
        e[0x26 + 2 * i] = 1;
        e[0x27 + 2 * i] = 1;
    }
    // Detailed timing: blanking 160/30 pixels/lines, sync 48+32 / 3+5.
    let (hblank, vblank) = (160u32, 30u32);
    let (htotal, vtotal) = (u32::from(width) + hblank, u32::from(height) + vblank);
    let clock_10khz = (htotal * vtotal * 60).div_ceil(10_000);
    let mut d = [0u8; 18];
    d[0..2].copy_from_slice(&(clock_10khz as u16).to_le_bytes());
    d[2] = width as u8;
    d[3] = hblank as u8;
    d[4] = (((width >> 8) as u8) << 4) | ((hblank >> 8) as u8 & 0xf);
    d[5] = height as u8;
    d[6] = vblank as u8;
    d[7] = (((height >> 8) as u8) << 4) | ((vblank >> 8) as u8 & 0xf);
    d[8] = 48;
    d[9] = 32;
    d[10] = (3 << 4) | 5;
    d[11] = 0;
    d[12] = 0x90; // 400 mm
    d[13] = 0x2c; // 300 mm
    d[14] = 0x11;
    d[17] = 0x1e; // digital separate, +h +v
    e[0x36..0x48].copy_from_slice(&d);
    let mut name = [0u8; 18];
    name[3] = 0xfc;
    name[5..18].copy_from_slice(b"QEMU Monitor\n");
    e[0x48..0x5a].copy_from_slice(&name);
    let mut range = [0u8; 18];
    range[3] = 0xfd;
    range[5..10].copy_from_slice(&[50, 125, 30, 160, 250]);
    range[10] = 0x01;
    range[11..18].copy_from_slice(&[0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20]);
    e[0x5a..0x6c].copy_from_slice(&range);
    e[0x6c + 3] = 0x10; // dummy descriptor
    e[0x7e] = extensions;
    for blk in 1..=usize::from(extensions) {
        let b = &mut e[blk * 128..(blk + 1) * 128];
        b[0] = 0x02; // CTA-861
        b[1] = 0x03;
        b[2] = 4;
    }
    for blk in 0..=usize::from(extensions) {
        let b = &mut e[blk * 128..(blk + 1) * 128];
        let sum = b[..127].iter().fold(0u8, |a, &x| a.wrapping_add(x));
        b[127] = 0u8.wrapping_sub(sum);
    }
    e
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(m: &mut BochsModel, i: u16, v: u16) {
        m.dispi_write(i, v);
    }

    #[test]
    fn enable_clears_and_fixes_up() {
        let mut m = BochsModel::new(ModelConfig {
            vram: 4 << 20,
            ..ModelConfig::default()
        });
        m.vram_mut().fill(0xaa);
        w(&mut m, VBE_DISPI_INDEX_BPP, 32);
        w(&mut m, VBE_DISPI_INDEX_XRES, 643);
        w(&mut m, VBE_DISPI_INDEX_YRES, 480);
        w(&mut m, VBE_DISPI_INDEX_ENABLE, 0x41);
        assert_eq!(m.dispi(VBE_DISPI_INDEX_XRES), 640);
        assert_eq!(m.dispi(VBE_DISPI_INDEX_VIRT_WIDTH), 640);
        assert_eq!(
            m.dispi(VBE_DISPI_INDEX_VIRT_HEIGHT),
            ((4 << 20) / 2560) as u16
        );
        assert_eq!(m.stats().clears, 1);
        assert!(m.vram()[..640 * 4 * 480].iter().all(|&b| b == 0));
        assert_eq!(m.vram()[640 * 4 * 480], 0xaa);
        // An offset past VRAM is pulled back.
        w(&mut m, VBE_DISPI_INDEX_Y_OFFSET, 2000);
        assert_eq!(m.dispi(VBE_DISPI_INDEX_Y_OFFSET), 0);
        w(&mut m, VBE_DISPI_INDEX_Y_OFFSET, 480);
        assert_eq!(m.scanout_base(), (480 * 2560, 2560));
    }

    #[test]
    fn edid_checksums() {
        let e = generate_edid(1280, 800, 1);
        assert_eq!(e.len(), 256);
        for b in e.chunks(128) {
            assert_eq!(b.iter().fold(0u8, |a, &x| a.wrapping_add(x)), 0);
        }
    }
}
