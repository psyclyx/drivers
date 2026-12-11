//! The control path: probe, mode set, scanout format and base (panning,
//! page flip), blanking, EDID.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`] | `bochs_pci_tbl[]` (`pci_match_id`) |
//! | [`Controller::new`] | `bochs_pci_probe` up to `bochs_load` (nothing touched) |
//! | [`Controller::identify`] | `bochs_hw_init()`: `ID`, `VIDEO_MEMORY_64K`, BAR0 size check, QEMU extensions, native byte order |
//! | [`Controller::mode_valid`] | `bochs_mode_config_mode_valid()` |
//! | [`Controller::set_mode`] | `bochs_hw_setmode()` (`bochs_crtc_helper_mode_set_nofb`) |
//! | [`Controller::set_format`] | `bochs_hw_setformat()` |
//! | [`Controller::set_base`], [`flip`](Controller::flip) | `bochs_hw_setbase()` (`bochs_primary_plane_helper_atomic_update`) |
//! | [`Controller::blank`] | `bochs_hw_blank()` (`atomic_enable`/`atomic_disable`) |
//! | [`Controller::read_edid`] | `bochs_hw_read_edid()`, `bochs_get_edid_block()` |
//! | [`Controller::preferred_mode`] | `bochs_connector_helper_get_modes()`'s preferred mode |

use fb::{Edid, Format, Fourcc, Geometry};
use hw::{Diag, PciKey, log};

use crate::error::{Error, Invalid, Result, Unsupported};
use crate::mode::{self, Layout, ModeStatus, Pan};
use crate::quirks::{BochsType, board_for};
use crate::regs::{
    Enable, PCI_VGA_EDID_SIZE, PCI_VGA_QEXT_BIG_ENDIAN, PCI_VGA_QEXT_LITTLE_ENDIAN,
    PCI_VGA_QEXT_REG_BYTEORDER, PCI_VGA_QEXT_REG_SIZE, VBE_DISPI_ID_MASK, VBE_DISPI_ID0,
    VBE_DISPI_INDEX_BANK, VBE_DISPI_INDEX_BPP, VBE_DISPI_INDEX_ENABLE, VBE_DISPI_INDEX_ID,
    VBE_DISPI_INDEX_VIDEO_MEMORY_64K, VBE_DISPI_INDEX_VIRT_HEIGHT, VBE_DISPI_INDEX_VIRT_WIDTH,
    VBE_DISPI_INDEX_X_OFFSET, VBE_DISPI_INDEX_XRES, VBE_DISPI_INDEX_Y_OFFSET, VBE_DISPI_INDEX_YRES,
    VGA_AR_ENABLE_DISPLAY, VGA_ATT_W, VGA_IS1_RC, VGA_MIS_COLOR, VGA_MIS_W,
};
use crate::transport::Transport;

/// What the caller knows about the PCI function: the table row, the
/// revision, and the BAR sizes its enumerator assigned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The `bochs_pci_tbl` row's type.
    pub kind: BochsType,
    /// `pdev->revision`: the QEMU extended registers exist from 2.
    pub revision: u8,
    /// `pci_resource_len(pdev, 0)`: the VRAM BAR (0 if BAR0 is not a
    /// memory BAR or is unassigned).
    pub vram_bar: u64,
    /// `pci_resource_len(pdev, 2)` (`iosize`): the MMIO BAR, bounding the
    /// QEMU extension size; 0 when driving the I/O ports.
    pub mmio_bar: u64,
    /// The `defx`/`defy` module parameters: the preferred mode without
    /// EDID.
    pub default_mode: (u16, u16),
}

impl Config {
    /// `defx`, `defy`.
    pub const DEFAULT_MODE: (u16, u16) = (1024, 768);

    /// The configuration for a PCI function `bochs-drm` binds (by id and
    /// subsystem, `bochs_pci_tbl`; the revision gates the QEMU extended
    /// registers), `None` otherwise. The BAR sizes are what the caller's
    /// enumerator assigned (`pci_resource_len`): configuration space holds
    /// them only through sizing, which is the bus owner's.
    #[must_use]
    pub const fn for_pci(key: PciKey, vram_bar: u64, mmio_bar: u64) -> Option<Self> {
        match board_for(key) {
            Some(kind) => Some(Self {
                kind,
                revision: key.revision,
                vram_bar,
                mmio_bar,
                default_mode: Self::DEFAULT_MODE,
            }),
            None => None,
        }
    }

    /// This configuration with other BAR sizes (the same function driven
    /// through another interface, or a test's odd BAR).
    #[must_use]
    pub const fn with_bars(mut self, vram_bar: u64, mmio_bar: u64) -> Self {
        self.vram_bar = vram_bar;
        self.mmio_bar = mmio_bar;
        self
    }
}

/// What [`Controller::identify`] found (`struct bochs_device`'s hardware
/// fields).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HwInfo {
    /// The `ID` register (`0xB0C0..=0xB0C5`).
    pub id: u16,
    /// `VIDEO_MEMORY_64K * 64 KiB`: VRAM as the device reports it.
    pub vram: u64,
    /// `fb_size`: the usable VRAM, `min(BAR0, vram)`.
    pub fb_size: u64,
    /// `qext_size`: bytes of QEMU extended registers (0 if none).
    pub qext_size: u32,
}

/// The framebuffer byte order the QEMU extension selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ByteOrder {
    /// `PCI_VGA_QEXT_LITTLE_ENDIAN`: scan out `XRGB8888`.
    Little,
    /// `PCI_VGA_QEXT_BIG_ENDIAN`: scan out `BGRX8888`.
    Big,
}

/// The DISPI registers as read back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DispiState {
    /// `XRES`.
    pub xres: u16,
    /// `YRES`.
    pub yres: u16,
    /// `BPP`.
    pub bpp: u16,
    /// `ENABLE`.
    pub enable: Enable,
    /// `VIRT_WIDTH`.
    pub virt_width: u16,
    /// `VIRT_HEIGHT`.
    pub virt_height: u16,
    /// `X_OFFSET`.
    pub x_offset: u16,
    /// `Y_OFFSET`.
    pub y_offset: u16,
}

/// One DISPI display.
///
/// Owns the register interface and what `struct bochs_device` caches:
/// the probe results, the programmed mode, the scanout byte order. One
/// CRTC, one plane; whoever owns this value owns the display.
#[derive(Debug)]
pub struct Controller<X> {
    xport: X,
    cfg: Config,
    hw: Option<HwInfo>,
    layout: Option<Layout>,
    order: ByteOrder,
    stride: u32,
}

impl<X: Transport> Controller<X> {
    /// Attach. Touches no register; rejects a configuration without a
    /// framebuffer BAR.
    pub fn new(xport: X, cfg: Config) -> Result<Self> {
        if cfg.vram_bar == 0 {
            return Err(Unsupported::NoFramebuffer.into());
        }
        Ok(Self {
            xport,
            cfg,
            hw: None,
            layout: None,
            order: ByteOrder::Little,
            stride: 0,
        })
    }

    /// The register interface.
    pub const fn transport(&self) -> &X {
        &self.xport
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// What [`identify`](Self::identify) found.
    pub const fn info(&self) -> Option<&HwInfo> {
        self.hw.as_ref()
    }
    /// The mode [`set_mode`](Self::set_mode) programmed.
    pub const fn layout(&self) -> Option<&Layout> {
        self.layout.as_ref()
    }
    /// The scanout byte order last selected.
    pub const fn byte_order(&self) -> ByteOrder {
        self.order
    }

    /// `bochs_hw_init()` from the `ID` read on: check the interface
    /// version, size VRAM (`VIDEO_MEMORY_64K`, capped by BAR0), find the
    /// QEMU extended registers on revision 2 and later and select native
    /// byte order through them.
    pub fn identify<H: Diag>(&mut self, hal: &H) -> Result<HwInfo> {
        let id = self.xport.dispi_read(VBE_DISPI_INDEX_ID);
        let vram = u64::from(self.xport.dispi_read(VBE_DISPI_INDEX_VIDEO_MEMORY_64K)) * 64 * 1024;
        // Either register reading all ones is a device that has left the
        // bus (no DISPI id is 0xffff, and 0xffff × 64 KiB of VRAM is more
        // than any BAR); Linux would carry on with the values.
        if id == 0xffff || vram == 0xffff * 64 * 1024 {
            return Err(Error::Gone);
        }
        if id & VBE_DISPI_ID_MASK != VBE_DISPI_ID0 {
            log!(hal, Error, "ID mismatch ({id:#06x})");
            return Err(Unsupported::IdMismatch(id).into());
        }
        let mut fb_size = self.cfg.vram_bar;
        if fb_size != vram {
            log!(hal, Error, "size mismatch: pci={fb_size}, bochs={vram}");
            fb_size = fb_size.min(vram);
        }
        log!(
            hal,
            Info,
            "found bochs VGA, ID {id:#x}; framebuffer {} kB, {}",
            fb_size / 1024,
            if self.xport.has_mmio() {
                "mmio"
            } else {
                "ioports"
            }
        );
        let mut qext_size = 0;
        if self.xport.has_mmio() && self.cfg.revision >= 2 {
            let size = self.xport.qext_read32(PCI_VGA_QEXT_REG_SIZE).unwrap_or(0);
            if size == u32::MAX {
                return Err(Error::Gone);
            }
            if size >= 4 && u64::from(size) <= self.cfg.mmio_bar {
                log!(hal, Debug, "found qemu ext regs, size {size}");
                qext_size = size;
            }
        }
        let info = HwInfo {
            id,
            vram,
            fb_size,
            qext_size,
        };
        self.hw = Some(info);
        // bochs_hw_set_native_endian()
        let native = if cfg!(target_endian = "big") {
            ByteOrder::Big
        } else {
            ByteOrder::Little
        };
        self.write_byte_order(native);
        Ok(info)
    }

    fn info_or(&self) -> Result<HwInfo> {
        self.hw.ok_or(Error::Invalid(Invalid::NotIdentified))
    }

    /// `bochs_hw_set_{big,little}_endian()`: nothing without at least 8
    /// bytes of extended registers. Returns whether it was written.
    fn write_byte_order(&mut self, order: ByteOrder) -> bool {
        if self.hw.is_none_or(|h| h.qext_size < 8) {
            return false;
        }
        let v = match order {
            ByteOrder::Little => PCI_VGA_QEXT_LITTLE_ENDIAN,
            ByteOrder::Big => PCI_VGA_QEXT_BIG_ENDIAN,
        };
        if self.xport.qext_write32(PCI_VGA_QEXT_REG_BYTEORDER, v) {
            self.order = order;
            true
        } else {
            false
        }
    }

    /// `bochs_mode_config_mode_valid()` against the probed VRAM.
    pub fn mode_valid(&self, width: u32, height: u32) -> Result<ModeStatus> {
        Ok(mode::mode_valid(width, height, self.info_or()?.fb_size))
    }

    /// `bochs_hw_setmode()`: disable, program 32 bpp at `width` x
    /// `height` with the virtual height filling VRAM and no panning, and
    /// enable the linear framebuffer. The device clears VRAM on enable.
    /// `Gone` when `ENABLE` reads back all ones afterwards.
    pub fn set_mode(&mut self, width: u16, height: u16) -> Result<Layout> {
        let hw = self.info_or()?;
        let status = mode::mode_valid(u32::from(width), u32::from(height), hw.fb_size);
        if status != ModeStatus::Ok {
            return Err(Invalid::Mode {
                width: width.into(),
                height: height.into(),
                status,
            }
            .into());
        }
        let l = Layout::new(width, height, hw.fb_size);
        let x = &self.xport;
        x.dispi_write(VBE_DISPI_INDEX_ENABLE, Enable::DISABLED.0);
        x.dispi_write(VBE_DISPI_INDEX_BPP, l.bpp);
        x.dispi_write(VBE_DISPI_INDEX_XRES, l.xres);
        x.dispi_write(VBE_DISPI_INDEX_YRES, l.yres);
        x.dispi_write(VBE_DISPI_INDEX_BANK, 0);
        x.dispi_write(VBE_DISPI_INDEX_VIRT_WIDTH, l.xres);
        x.dispi_write(VBE_DISPI_INDEX_VIRT_HEIGHT, l.yres_virtual);
        x.dispi_write(VBE_DISPI_INDEX_X_OFFSET, 0);
        x.dispi_write(VBE_DISPI_INDEX_Y_OFFSET, 0);
        x.dispi_write(VBE_DISPI_INDEX_ENABLE, Enable::LFB.0);
        // Not in Linux: one read back, so a mode is never reported set on
        // a device that has left the bus (every write above went nowhere).
        if x.dispi_read(VBE_DISPI_INDEX_ENABLE) == 0xffff {
            return Err(Error::Gone);
        }
        self.layout = Some(l);
        self.stride = l.stride;
        Ok(l)
    }

    /// `bochs_hw_setformat()`: `XRGB8888` selects little-endian scanout,
    /// `BGRX8888` big-endian, through the QEMU byte-order register.
    ///
    /// Linux silently does nothing when the register is absent; here
    /// `BGRX8888` is then [`Unsupported::ByteOrder`] (the device would
    /// scan out the wrong colours), and `XRGB8888` is accepted only where
    /// the device's default order is little-endian.
    pub fn set_format(&mut self, format: Fourcc) -> Result<()> {
        let order = match Format::from_fourcc(format) {
            Some(Format::Xrgb8888) => ByteOrder::Little,
            Some(Format::Bgrx8888) => ByteOrder::Big,
            _ => return Err(Unsupported::Format(format).into()),
        };
        if self.write_byte_order(order) || (order == ByteOrder::Little && self.order == order) {
            Ok(())
        } else {
            Err(Unsupported::ByteOrder.into())
        }
    }

    /// `bochs_hw_setbase(x, y, stride, addr)`: scan out from VRAM byte
    /// `addr`, plane origin `(x, y)`, lines `stride` bytes apart. Checks
    /// that the visible mode stays inside VRAM (QEMU would otherwise reset
    /// the offsets to 0 behind the driver's back, `vbe_fixup_regs`).
    pub fn set_base(&mut self, x: u32, y: u32, stride: u32, addr: u64) -> Result<Pan> {
        let hw = self.info_or()?;
        let l = self.layout.ok_or(Error::Invalid(Invalid::NoMode))?;
        let p = mode::pan(x, y, stride, addr, l.bpp).ok_or(Invalid::Pan { stride, addr })?;
        // First byte shown, then the end of the last visible line.
        let start = u64::from(p.y_offset) * u64::from(stride) + u64::from(p.x_offset) * 4;
        let end = start
            + u64::from(l.yres.saturating_sub(1)) * u64::from(stride)
            + u64::from(l.xres) * u64::from(mode::CPP);
        if end > hw.fb_size {
            return Err(Invalid::OutOfVram {
                end,
                fb_size: hw.fb_size,
            }
            .into());
        }
        self.xport
            .dispi_write(VBE_DISPI_INDEX_VIRT_WIDTH, p.virt_width);
        self.xport.dispi_write(VBE_DISPI_INDEX_X_OFFSET, p.x_offset);
        self.xport.dispi_write(VBE_DISPI_INDEX_Y_OFFSET, p.y_offset);
        self.stride = stride;
        Ok(p)
    }

    /// Page flip: scan out page `page` of the current mode
    /// ([`Layout::page_offset`]) at the mode's stride.
    pub fn flip(&mut self, page: u32) -> Result<Pan> {
        let l = self.layout.ok_or(Error::Invalid(Invalid::NoMode))?;
        self.set_base(0, 0, l.stride, l.page_offset(page))
    }

    /// The current scanout as a `fb` geometry over VRAM offset 0
    /// (`bochs` always scans out from offset 0 after a damage copy): the
    /// mode's size at the last programmed stride, in the format the byte
    /// order selects. Map VRAM (BAR0, `fb_size` bytes) and wrap it in a
    /// `fb::Surface` with this to draw.
    pub fn scanout_geometry(&self) -> Option<Geometry> {
        let l = self.layout?;
        let f = match self.order {
            ByteOrder::Little => Format::Xrgb8888,
            ByteOrder::Big => Format::Bgrx8888,
        };
        Geometry::new(u32::from(l.xres), u32::from(l.yres), self.stride, f).ok()
    }

    /// `bochs_hw_blank()`: select colour emulation so `IS1` is at `0x3da`,
    /// read it to reset the attribute flip-flop, then write the attribute
    /// index with the display-enable bit (`0x20`) cleared to blank or set
    /// to show. A no-op on `bochs-display`, which has no VGA.
    pub fn blank(&self, blank: bool) {
        self.xport.vga_write8(VGA_MIS_W, VGA_MIS_COLOR);
        let _ = self.xport.vga_read8(VGA_IS1_RC);
        self.xport
            .vga_write8(VGA_ATT_W, if blank { 0 } else { VGA_AR_ENABLE_DISPLAY });
    }

    /// Leave DISPI mode (`ENABLE = 0`, the first write of
    /// `bochs_hw_setmode`): the device returns to VGA text, and the mode is
    /// forgotten.
    pub fn disable(&mut self) {
        self.xport
            .dispi_write(VBE_DISPI_INDEX_ENABLE, Enable::DISABLED.0);
        self.layout = None;
    }

    /// Read every DISPI register back.
    pub fn read_state(&self) -> DispiState {
        let r = |i| self.xport.dispi_read(i);
        DispiState {
            xres: r(VBE_DISPI_INDEX_XRES),
            yres: r(VBE_DISPI_INDEX_YRES),
            bpp: r(VBE_DISPI_INDEX_BPP),
            enable: Enable(r(VBE_DISPI_INDEX_ENABLE)),
            virt_width: r(VBE_DISPI_INDEX_VIRT_WIDTH),
            virt_height: r(VBE_DISPI_INDEX_VIRT_HEIGHT),
            x_offset: r(VBE_DISPI_INDEX_X_OFFSET),
            y_offset: r(VBE_DISPI_INDEX_Y_OFFSET),
        }
    }

    /// `bochs_hw_read_edid()`: if the first 8 bytes of the BAR are the
    /// EDID header, copy the base block and as many of its extension blocks
    /// as fit both `buf` and the 1 KiB window (`drm_edid_read_custom` with
    /// `bochs_get_edid_block`). Returns the bytes copied, `None` when there
    /// is no EDID (no MMIO BAR, EDID disabled in QEMU, or `buf` shorter
    /// than a block).
    pub fn read_edid(&self, buf: &mut [u8]) -> Option<usize> {
        let mut header = [0u8; 8];
        for (i, b) in header.iter_mut().enumerate() {
            *b = self.xport.edid_read8(i)?;
        }
        if fb::edid::header_score(&header) != 8 || buf.len() < fb::edid::EDID_LENGTH {
            return None;
        }
        let block = fb::edid::EDID_LENGTH;
        let read = |buf: &mut [u8], start: usize| -> Option<()> {
            for (i, b) in buf.iter_mut().enumerate() {
                *b = self.xport.edid_read8(start + i)?;
            }
            Some(())
        };
        read(&mut buf[..block], 0)?;
        let blocks = (1 + usize::from(buf[0x7e]))
            .min(buf.len() / block)
            .min(PCI_VGA_EDID_SIZE / block);
        for n in 1..blocks {
            read(&mut buf[n * block..(n + 1) * block], n * block)?;
        }
        Some(blocks * block)
    }

    /// The mode `bochs_connector_helper_get_modes()` marks preferred: the
    /// EDID's first detailed timing when the device has EDID and the mode
    /// is valid here, else `defx`x`defy`.
    pub fn preferred_mode(&self) -> (u16, u16) {
        let mut buf = [0u8; fb::edid::EDID_LENGTH];
        let from_edid = self
            .read_edid(&mut buf)
            .and_then(|_| Edid::new(&buf[..]).ok())
            .and_then(|e| e.preferred_mode())
            .map(|m| (m.hdisplay, m.vdisplay))
            .filter(|&(w, h)| {
                self.mode_valid(w.into(), h.into())
                    .is_ok_and(|s| s == ModeStatus::Ok)
            });
        from_edid.unwrap_or(self.cfg.default_mode)
    }
}
