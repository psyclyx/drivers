//! `halos-bochs` + `halos-fb`, one scenario per machine:
//!
//! * `bochs_display` (aarch64 `virt`): `-device bochs-display` through its
//!   MMIO BAR.
//! * `bochs_vga_ports` (x86 q35): `-device VGA` through the legacy DISPI
//!   I/O ports.

#[cfg(target_arch = "aarch64")]
pub use display::display;
#[cfg(target_arch = "x86_64")]
pub use vga::vga_ports;

/// The Bochs/QEMU display id.
const VENDOR_BOCHS: u16 = 0x1234;
/// `bochs-display`, `VGA`, `secondary-vga`.
const DEVICE_BOCHS: u16 = 0x1111;

fn err(what: &str, e: impl core::fmt::Display) -> crate::runner::Failure {
    crate::runner::Failure::new(false, format_args!("{what}: {e}"))
}

#[cfg(target_arch = "aarch64")]
mod display {
    //! `halos-bochs` + `halos-fb` against QEMU's `-device bochs-display`
    //! (`xres=800,yres=600`): probe the DISPI interface through the MMIO BAR,
    //! read and decode the EDID, set the preferred mode, draw a test pattern
    //! into VRAM with `fb` and read it back, flip to a second page and
    //! back, and print a checksum of the visible frame that
    //! `scripts/qemu-screendump.sh` compares with a QEMU `screendump`.

    use crate::mmio::map;
    use halos::pure::drivers::bochs::{Config, Controller, MmioTransport};
    use halos::pure::drivers::fb::fourcc::DRM_FORMAT_XRGB8888;
    use halos::pure::drivers::fb::{Edid, MonoImage, Rect, Rgb, Rop, Surface};
    use halos::pure::drivers::hw::{PciId, PciKey};

    use crate::bus::FunctionConfig;
    use crate::ctx::Ctx;
    use crate::runner::Result;
    use crate::{ensure, fail, println, skip};

    use super::{DEVICE_BOCHS, VENDOR_BOCHS, err};

    /// What `-device bochs-display,xres=800,yres=600` advertises in EDID.
    const EDID_MODE: (u16, u16) = (800, 600);

    /// SMPTE-like colour bars over the whole width.
    const BARS: [Rgb; 8] = [
        Rgb::new(255, 255, 255),
        Rgb::new(255, 255, 0),
        Rgb::new(0, 255, 255),
        Rgb::new(0, 255, 0),
        Rgb::new(255, 0, 255),
        Rgb::new(255, 0, 0),
        Rgb::new(0, 0, 255),
        Rgb::new(0, 0, 0),
    ];

    /// An 8x8 "P", drawn as a row of glyphs across the bottom band.
    const GLYPH: [u8; 8] = [0xfc, 0xc6, 0xc6, 0xfc, 0xc0, 0xc0, 0xc0, 0x00];

    /// FNV-1a over the visible pixels as `XRGB` words, little-endian, row by
    /// row: the same function `bochs_model::Frame::checksum` and the
    /// screendump script compute.
    fn frame_checksum(s: &Surface<'_>) -> u64 {
        let g = *s.geometry();
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for y in 0..g.height() {
            for x in 0..g.width() {
                let p = s.pixel(x, y).unwrap_or(0) & 0x00ff_ffff;
                for b in p.to_le_bytes() {
                    h ^= u64::from(b);
                    h = h.wrapping_mul(0x0100_0000_01b3);
                }
            }
        }
        h
    }

    /// Probe, EDID, mode set, draw, read back, flip.
    #[allow(clippy::many_single_char_names)] // one linear walk through the bring-up
    pub fn display(ctx: &mut Ctx) -> Result {
        let Some(func) = ctx
            .pci
            .find(PciId::new(VENDOR_BOCHS, DEVICE_BOCHS))
            .copied()
        else {
            skip!("no bochs-display on the bus");
        };
        let (Some((vram_addr, vram_len)), Some((mmio_addr, mmio_len))) = (
            func.bar_mem(0).map(|r| (r.start, r.size())),
            func.bar_mem(2).map(|r| (r.start, r.size())),
        ) else {
            fail!(
                "{}: BAR0 (VRAM) and BAR2 (MMIO) must be memory BARs",
                func.bdf
            );
        };
        let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
        let Some(cfg) = Config::for_pci(PciKey::read_from(&pci), vram_len, mmio_len) else {
            fail!(
                "bochs-drm would not bind {:04x}:{:04x}",
                func.id().vendor,
                func.id().device
            );
        };
        println!(
            "  {} {:04x}:{:04x} rev {} {:?}: VRAM {:#x}+{:#x}, MMIO {:#x}+{:#x}",
            func.bdf,
            func.id().vendor,
            func.id().device,
            cfg.revision,
            cfg.kind,
            vram_addr,
            vram_len,
            mmio_addr,
            mmio_len
        );
        // SAFETY: the enumerator assigned BAR2 to `mmio_addr..+mmio_len` in the
        // PCIe MMIO window (device memory with the MMU off) and enabled memory
        // decoding; it is wrapped once, here.
        let bar2 = unsafe { map("bochs", mmio_addr as *mut u8, mmio_len as usize) };
        let mut dev =
            Controller::new(MmioTransport::new(bar2), cfg).map_err(|e| err("attach", e))?;
        let info = dev.identify(&ctx.hal).map_err(|e| err("identify", e))?;
        println!(
            "  DISPI ID {:#06x}, VRAM {} KiB (fb {} KiB), QEMU ext {} bytes",
            info.id,
            info.vram / 1024,
            info.fb_size / 1024,
            info.qext_size
        );
        ensure!(info.id & 0xfff0 == 0xb0c0, "ID {:#x}", info.id);
        ensure!(
            info.fb_size == vram_len,
            "VRAM {} vs BAR {}",
            info.fb_size,
            vram_len
        );

        let mut edid = [0u8; 256];
        let Some(n) = dev.read_edid(&mut edid) else {
            fail!("no EDID in the MMIO BAR");
        };
        let e = Edid::new(&edid[..128]).map_err(|e| err("EDID", e))?;
        let pm = e
            .preferred_mode()
            .ok_or_else(|| err("EDID", "no detailed timing"))?;
        let m = e.manufacturer();
        let name = e.monitor_name();
        println!(
            "  EDID {n} bytes, v{}.{}, {}{}{} {:#06x}, \"{}\", preferred {}x{}@{} ({} kHz), {} extension(s)",
            e.version().0,
            e.version().1,
            m[0] as char,
            m[1] as char,
            m[2] as char,
            e.product(),
            name.as_ref().and_then(|t| t.as_str()).unwrap_or("?"),
            pm.hdisplay,
            pm.vdisplay,
            pm.vrefresh(),
            pm.clock_khz,
            e.extensions()
        );
        ensure!(
            (pm.hdisplay, pm.vdisplay) == EDID_MODE,
            "EDID preferred {}x{}, expected {}x{}",
            pm.hdisplay,
            pm.vdisplay,
            EDID_MODE.0,
            EDID_MODE.1
        );

        let (w, h) = dev.preferred_mode();
        let l = dev.set_mode(w, h).map_err(|e| err("set_mode", e))?;
        dev.set_format(DRM_FORMAT_XRGB8888)
            .map_err(|e| err("set_format", e))?;
        dev.blank(false);
        let st = dev.read_state();
        println!(
            "  mode {}x{}x{} stride {} virtual {}x{} ({} pages); readback {}x{}x{} enable {:#x} virt {}x{}",
            l.xres,
            l.yres,
            l.bpp,
            l.stride,
            l.xres,
            l.yres_virtual,
            l.pages(),
            st.xres,
            st.yres,
            st.bpp,
            st.enable.0,
            st.virt_width,
            st.virt_height
        );
        ensure!((st.xres, st.yres, st.bpp) == (w, h, 32), "mode readback");
        ensure!(
            st.virt_height == l.yres_virtual,
            "QEMU computed virtual height {}",
            st.virt_height
        );

        let g = dev
            .scanout_geometry()
            .ok_or_else(|| err("geometry", "no mode"))?;
        // SAFETY: BAR0 is `vram_addr..+vram_len`, assigned and decoded by the
        // enumerator; nothing else maps it, and the slice is dropped before
        // the scenario returns. Accesses are plain loads and stores to device
        // memory (MMU off), which the device tolerates at any width.
        let vram =
            unsafe { core::slice::from_raw_parts_mut(vram_addr as *mut u8, vram_len as usize) };
        let mut s = Surface::new(vram, g).map_err(|e| err("surface", e))?;
        let bw = g.width() / 8;
        let band = g.height() * 3 / 4;
        for (i, c) in BARS.iter().enumerate() {
            let px = c.to_xrgb8888();
            s.fill(
                Rect::new((i as u32 * bw).cast_signed(), 0, bw, band),
                px,
                Rop::Copy,
            );
        }
        s.fill(
            Rect::new(0, band.cast_signed(), g.width(), g.height() - band),
            0x0010_1010,
            Rop::Copy,
        );
        let img = MonoImage {
            width: 8,
            height: 8,
            data: &GLYPH,
        };
        for col in 0..g.width() / 16 {
            s.blit_mono(
                (col * 16 + 4).cast_signed(),
                (band + 16).cast_signed(),
                &img,
                0x00ff_ff00,
                0x0010_1010,
            )
            .map_err(|e| err("glyph", e))?;
        }
        // Scroll the glyph row down by 16 lines, as fbcon would.
        s.copy_area(
            Rect::new(0, (band + 16).cast_signed(), g.width(), 8),
            0,
            (band + 32).cast_signed(),
        );
        for (i, c) in BARS.iter().enumerate() {
            let x = i as u32 * bw + bw / 2;
            let got = s.pixel(x, band / 2).unwrap_or(0);
            ensure!(got == c.to_xrgb8888(), "bar {i} at x={x}: {got:#08x}");
        }
        ensure!(s.pixel(4, band + 16) == Some(0x00ff_ff00), "glyph pixel");
        ensure!(
            s.pixel(4, band + 32) == Some(0x00ff_ff00),
            "scrolled glyph pixel"
        );
        let sum = frame_checksum(&s);
        println!(
            "  drew bars + glyphs; VRAM read back ok; frame {}x{} fnv1a {:#018x}",
            g.width(),
            g.height(),
            sum
        );
        println!("BOCHS_FRAME_FNV1A={sum:#018x} {}x{}", g.width(), g.height());

        // Page 1: fill solid blue, flip to it, check the device's offset, flip back.
        if l.pages() >= 2 {
            let off = l.page_offset(1) as usize;
            let page = &mut s.bytes_mut()[off..off + g.size()];
            for px in page.as_chunks_mut::<4>().0 {
                *px = 0x0000_00ffu32.to_le_bytes();
            }
            let p = dev.flip(1).map_err(|e| err("flip", e))?;
            let st = dev.read_state();
            ensure!(
                st.y_offset == p.y_offset && st.y_offset == h,
                "Y_OFFSET {} after flip",
                st.y_offset
            );
            dev.flip(0).map_err(|e| err("flip back", e))?;
            ensure!(dev.read_state().y_offset == 0, "Y_OFFSET after flip back");
            println!("  page flip to {} lines down and back ok", p.y_offset);
        }
        hold(ctx);
        Ok(())
    }

    /// With `bochs-hold`, keep the test pattern on screen for a few seconds
    /// after announcing it, so `scripts/qemu-screendump.sh` can take a QEMU
    /// `screendump` and compare it with the checksum printed above.
    #[cfg(feature = "bochs-hold")]
    fn hold(ctx: &Ctx) {
        use halos::pure::drivers::hw::Hal;
        println!("BOCHS_HOLD");
        let until = ctx.hal.now() + core::time::Duration::from_secs(4);
        while ctx.hal.now() < until {
            core::hint::spin_loop();
        }
    }

    #[cfg(not(feature = "bochs-hold"))]
    fn hold(_: &Ctx) {}
}

#[cfg(target_arch = "x86_64")]
mod vga {
    //! `halos-bochs` + `halos-fb` against QEMU's `-device VGA` (the `-vga std`
    //! card) on q35, through the legacy DISPI I/O ports `0x1ce`/`0x1cf` and the
    //! VGA attribute controller at `0x3c0` (`PortTransport` over
    //! `PortWindow::new(ports, 0)`); the same device's MMIO BAR is probed too
    //! and must agree, and supplies the EDID the ports cannot. Mode set,
    //! blank/unblank, a test pattern drawn into VRAM and read back, a page
    //! flip.

    use crate::mmio::map;
    use halos::pure::drivers::bochs::{Config, Controller, MmioTransport, PortTransport};
    use halos::pure::drivers::fb::fourcc::DRM_FORMAT_XRGB8888;
    use halos::pure::drivers::fb::{Edid, Rect, Rgb, Rop, Surface};
    use halos::pure::drivers::hw::{PciConfig, PciId, PciKey, PortWindow};

    use crate::bus::FunctionConfig;
    use crate::ctx::Ctx;
    use crate::runner::Result;
    use crate::{ensure, fail, println, skip};

    use super::{DEVICE_BOCHS, VENDOR_BOCHS, err};

    /// `PCI_COMMAND` and its I/O-space enable.
    const PCI_COMMAND: u16 = 0x04;
    const PCI_COMMAND_IO: u16 = 1 << 0;

    /// Probe over ports and MMIO, set the default mode over ports, draw, flip.
    #[allow(clippy::many_single_char_names)] // one linear walk through the bring-up
    pub fn vga_ports(ctx: &mut Ctx) -> Result {
        let Some(func) = ctx
            .pci
            .find(PciId::new(VENDOR_BOCHS, DEVICE_BOCHS))
            .copied()
        else {
            skip!("no -device VGA on the bus");
        };
        let Some((vram_addr, vram_len)) = func.bar_mem(0).map(|r| (r.start, r.size())) else {
            fail!("{}: BAR0 (VRAM) is not a memory BAR", func.bdf);
        };
        let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
        // The enumerator leaves I/O decoding off; the VGA ports need it.
        let cmd = pci.read16(PCI_COMMAND);
        pci.write16(PCI_COMMAND, cmd | PCI_COMMAND_IO);
        let Some(cfg) = Config::for_pci(PciKey::read_from(&pci), vram_len, 0) else {
            fail!(
                "bochs-drm would not bind {:04x}:{:04x}",
                func.id().vendor,
                func.id().device
            );
        };
        println!(
            "  {} {:04x}:{:04x} rev {} {:?}: VRAM {:#x}+{:#x}, PCI_COMMAND {:#06x}",
            func.bdf,
            func.id().vendor,
            func.id().device,
            cfg.revision,
            cfg.kind,
            vram_addr,
            vram_len,
            pci.read16(PCI_COMMAND)
        );

        // The MMIO view of the same registers, when the BAR is there.
        if let Some((mmio_addr, mmio_len)) = func.bar_mem(2).map(|r| (r.start, r.size())) {
            // SAFETY: the enumerator assigned BAR2 to `mmio_addr..+mmio_len`
            // in the uncached MMIO window and enabled memory decoding; this
            // wrapper lives for this block only.
            let bar2 = unsafe { map("bochs", mmio_addr as *mut u8, mmio_len as usize) };
            let mut over_mmio =
                Controller::new(MmioTransport::new(bar2), cfg.with_bars(vram_len, mmio_len))
                    .map_err(|e| err("attach (mmio)", e))?;
            let info = over_mmio
                .identify(&ctx.hal)
                .map_err(|e| err("identify (mmio)", e))?;
            let mut edid = [0u8; 256];
            let pm = over_mmio
                .read_edid(&mut edid)
                .and_then(|_| Edid::new(&edid[..128]).ok())
                .and_then(|e| e.preferred_mode());
            println!(
                "  MMIO BAR {:#x}: ID {:#06x}, qext {} bytes, EDID preferred {:?}",
                mmio_addr,
                info.id,
                info.qext_size,
                pm.map(|m| (m.hdisplay, m.vdisplay, m.vrefresh()))
            );
        }

        let ports = PortTransport::new(PortWindow::new(ctx.ports_for("bochs"), 0));
        let mut dev = Controller::new(ports, cfg).map_err(|e| err("attach (ports)", e))?;
        let info = dev
            .identify(&ctx.hal)
            .map_err(|e| err("identify (ports)", e))?;
        println!(
            "  ports 0x1ce/0x1cf: DISPI ID {:#06x}, VRAM {} KiB, EDID over ports: {}",
            info.id,
            info.fb_size / 1024,
            dev.read_edid(&mut [0u8; 128]).is_some()
        );
        ensure!(info.id & 0xfff0 == 0xb0c0, "ID {:#x}", info.id);
        let (w, h) = dev.preferred_mode();
        ensure!(
            (w, h) == (1024, 768),
            "no EDID over ports: defx x defy, got {w}x{h}"
        );
        let l = dev.set_mode(w, h).map_err(|e| err("set_mode", e))?;
        dev.set_format(DRM_FORMAT_XRGB8888)
            .map_err(|e| err("set_format", e))?;
        dev.blank(true);
        dev.blank(false);
        let st = dev.read_state();
        println!(
            "  mode {}x{}x{} stride {} ({} pages); readback {}x{}x{} enable {:#x} virt {}x{}",
            l.xres,
            l.yres,
            l.bpp,
            l.stride,
            l.pages(),
            st.xres,
            st.yres,
            st.bpp,
            st.enable.0,
            st.virt_width,
            st.virt_height
        );
        ensure!((st.xres, st.yres, st.bpp) == (w, h, 32), "mode readback");

        let g = dev
            .scanout_geometry()
            .ok_or_else(|| err("geometry", "no mode"))?;
        // SAFETY: BAR0 is `vram_addr..+vram_len`, assigned and decoded by the
        // enumerator, mapped uncached by the boot page tables; nothing else
        // maps it and the slice is dropped before the scenario returns.
        let vram =
            unsafe { core::slice::from_raw_parts_mut(vram_addr as *mut u8, vram_len as usize) };
        let mut s = Surface::new(vram, g).map_err(|e| err("surface", e))?;
        let colours = [
            Rgb::new(200, 30, 30),
            Rgb::new(30, 200, 30),
            Rgb::new(30, 30, 200),
            Rgb::new(240, 240, 240),
        ];
        let qh = g.height() / 4;
        for (i, c) in colours.iter().enumerate() {
            s.fill(
                Rect::new(0, (i as u32 * qh).cast_signed(), g.width(), qh),
                c.to_xrgb8888(),
                Rop::Copy,
            );
        }
        // XOR a box across the bands twice: back to where it was.
        let r = Rect::new(100, 100, 300, 400);
        s.fill(r, 0x00ff_ffff, Rop::Xor);
        ensure!(
            s.pixel(150, 150) == Some(colours[0].to_xrgb8888() ^ 0x00ff_ffff),
            "xor"
        );
        s.fill(r, 0x00ff_ffff, Rop::Xor);
        for (i, c) in colours.iter().enumerate() {
            let got = s.pixel(g.width() / 2, i as u32 * qh + qh / 2).unwrap_or(0);
            ensure!(got == c.to_xrgb8888(), "band {i}: {got:#08x}");
        }
        println!("  drew four bands, XOR box on and off; VRAM read back ok");

        if l.pages() >= 2 {
            let p = dev.flip(1).map_err(|e| err("flip", e))?;
            ensure!(
                dev.read_state().y_offset == p.y_offset,
                "Y_OFFSET after flip"
            );
            dev.flip(0).map_err(|e| err("flip back", e))?;
            println!("  page flip to line {} and back ok", p.y_offset);
        }
        Ok(())
    }
}
