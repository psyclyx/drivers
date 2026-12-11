//! `pure-bochs` + `pure-fb` against QEMU's `-device bochs-display`
//! (`xres=800,yres=600`): probe the DISPI interface through the MMIO BAR,
//! read and decode the EDID, set the preferred mode, draw a test pattern
//! into VRAM with `pure_fb` and read it back, flip to a second page and
//! back, and print a checksum of the visible frame that
//! `scripts/qemu-screendump.sh` compares with a QEMU `screendump`.

use hal_baremetal::VolatileMmio;
use pure_bochs::pure_fb::fourcc::DRM_FORMAT_XRGB8888;
use pure_bochs::pure_fb::{Edid, MonoImage, Rect, Rgb, Rop, Surface};
use pure_bochs::{Config, Controller, MmioTransport};

use crate::ctx::Ctx;
use crate::pci::FunctionConfig;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// The Bochs/QEMU display id.
const VENDOR_BOCHS: u16 = 0x1234;
/// `bochs-display`, `VGA`, `secondary-vga`.
const DEVICE_BOCHS: u16 = 0x1111;
/// What `-device bochs-display,xres=800,yres=600` advertises in EDID.
const EDID_MODE: (u16, u16) = (800, 600);

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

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
/// row: the same function `pure_bochs_model::Frame::checksum` and the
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
    let Some(func) = ctx.pci.find(VENDOR_BOCHS, DEVICE_BOCHS).copied() else {
        skip!("no bochs-display on the bus");
    };
    let (Some((vram_addr, vram_len)), Some((mmio_addr, mmio_len))) =
        (func.bar_mem(0), func.bar_mem(2))
    else {
        fail!(
            "{}: BAR0 (VRAM) and BAR2 (MMIO) must be memory BARs",
            func.bdf
        );
    };
    let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(cfg) = Config::for_pci_config(&pci, vram_len, mmio_len) else {
        fail!(
            "bochs-drm would not bind {:04x}:{:04x}",
            func.vendor,
            func.device
        );
    };
    println!(
        "  {} {:04x}:{:04x} rev {} {:?}: VRAM {:#x}+{:#x}, MMIO {:#x}+{:#x}",
        func.bdf,
        func.vendor,
        func.device,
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
    let bar2 = unsafe { VolatileMmio::new(mmio_addr as *mut u8, mmio_len as usize) };
    let mut dev = Controller::new(MmioTransport::new(bar2), cfg).map_err(|e| err("attach", e))?;
    let info = dev.probe(&ctx.hal).map_err(|e| err("probe", e))?;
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
    let vram = unsafe { core::slice::from_raw_parts_mut(vram_addr as *mut u8, vram_len as usize) };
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
    use pure_hw::Hal;
    println!("BOCHS_HOLD");
    let until = ctx.hal.now() + core::time::Duration::from_secs(4);
    while ctx.hal.now() < until {
        core::hint::spin_loop();
    }
}

#[cfg(not(feature = "bochs-hold"))]
fn hold(_: &Ctx) {}
