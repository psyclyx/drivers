//! `pure-bochs` + `pure-fb` against QEMU's `-device VGA` (the `-vga std`
//! card) on q35, through the legacy DISPI I/O ports `0x1ce`/`0x1cf` and the
//! VGA attribute controller at `0x3c0` (`PortTransport` over
//! `PortWindow::new(ports, 0)`); the same device's MMIO BAR is probed too
//! and must agree, and supplies the EDID the ports cannot. Mode set,
//! blank/unblank, a test pattern drawn into VRAM and read back, a page
//! flip.

use hal_baremetal::VolatileMmio;
use pure_bochs::pure_fb::fourcc::DRM_FORMAT_XRGB8888;
use pure_bochs::pure_fb::{Edid, Rect, Rgb, Rop, Surface};
use pure_bochs::{Config, Controller, MmioTransport, PortTransport};
use pure_hw::{PciConfig, PortWindow};

use crate::ctx::Ctx;
use crate::pci::FunctionConfig;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// The Bochs/QEMU display id.
const VENDOR_BOCHS: u16 = 0x1234;
/// `VGA`, `secondary-vga`, `bochs-display`.
const DEVICE_BOCHS: u16 = 0x1111;
/// `PCI_COMMAND` and its I/O-space enable.
const PCI_COMMAND: u16 = 0x04;
const PCI_COMMAND_IO: u16 = 1 << 0;

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

/// Probe over ports and MMIO, set the default mode over ports, draw, flip.
#[allow(clippy::many_single_char_names)] // one linear walk through the bring-up
pub fn vga_ports(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(VENDOR_BOCHS, DEVICE_BOCHS).copied() else {
        skip!("no -device VGA on the bus");
    };
    let Some((vram_addr, vram_len)) = func.bar_mem(0) else {
        fail!("{}: BAR0 (VRAM) is not a memory BAR", func.bdf);
    };
    let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
    // The enumerator leaves I/O decoding off; the VGA ports need it.
    let cmd = pci.read16(PCI_COMMAND);
    pci.write16(PCI_COMMAND, cmd | PCI_COMMAND_IO);
    let Some(cfg) = Config::for_pci_config(&pci, vram_len, 0) else {
        fail!(
            "bochs-drm would not bind {:04x}:{:04x}",
            func.vendor,
            func.device
        );
    };
    println!(
        "  {} {:04x}:{:04x} rev {} {:?}: VRAM {:#x}+{:#x}, PCI_COMMAND {:#06x}",
        func.bdf,
        func.vendor,
        func.device,
        cfg.revision,
        cfg.kind,
        vram_addr,
        vram_len,
        pci.read16(PCI_COMMAND)
    );

    // The MMIO view of the same registers, when the BAR is there.
    if let Some((mmio_addr, mmio_len)) = func.bar_mem(2) {
        // SAFETY: the enumerator assigned BAR2 to `mmio_addr..+mmio_len`
        // in the uncached MMIO window and enabled memory decoding; this
        // wrapper lives for this block only.
        let bar2 = unsafe { VolatileMmio::new(mmio_addr as *mut u8, mmio_len as usize) };
        let mut over_mmio =
            Controller::new(MmioTransport::new(bar2), cfg.with_bars(vram_len, mmio_len))
                .map_err(|e| err("attach (mmio)", e))?;
        let info = over_mmio
            .probe(&ctx.hal)
            .map_err(|e| err("probe (mmio)", e))?;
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

    let ports = PortTransport::new(PortWindow::new(ctx.ports, 0));
    let mut dev = Controller::new(ports, cfg).map_err(|e| err("attach (ports)", e))?;
    let info = dev.probe(&ctx.hal).map_err(|e| err("probe (ports)", e))?;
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
    let vram = unsafe { core::slice::from_raw_parts_mut(vram_addr as *mut u8, vram_len as usize) };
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
