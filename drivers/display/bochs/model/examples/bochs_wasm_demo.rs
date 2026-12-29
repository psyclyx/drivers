//! The driver, `fb`, the model and the simulator compiled to
//! WebAssembly: probe a `bochs-display`, read its EDID, set the preferred
//! mode, draw colour bars and a glyph, flip pages, and checksum what the
//! display shows.
//!
//! ```text
//! cargo build -p halos-bochs-model --example bochs_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/bochs_wasm_demo.wasm
//! ```

use bochs::{Config, Controller, MmioTransport, PciId};
use bochs_model::{BochsModel, ModelConfig};
use fb::fourcc::DRM_FORMAT_XRGB8888;
use fb::{Edid, MonoImage, Rect, Rgb, Rop, Surface};
use hw::{BusAddr, PciKey};
use sim::Sim;

fn main() {
    let mcfg = ModelConfig {
        edid: Some((800, 600)),
        ..ModelConfig::bochs_display()
    };
    let vram = mcfg.vram as u64;
    let sim = Sim::new(BochsModel::new(mcfg), BusAddr(0));
    sim.set_tracing(false);
    let key = PciKey::new(PciId::new(0x1234, 0x1111))
        .with_subsystem(PciId::new(0x1af4, 0x1100))
        .with_revision(2);
    let cfg = Config::for_pci(key, vram, 0x1000).expect("bochs-drm binds 1234:1111");
    let mut dev = Controller::new(MmioTransport::new(sim.mmio()), cfg).expect("attach");
    let info = dev.identify(&sim).expect("identify");
    println!(
        "bochs ID {:#06x}, {} KiB VRAM, qext {} bytes",
        info.id,
        info.fb_size / 1024,
        info.qext_size
    );
    let mut edid = [0u8; 256];
    if let Some(n) = dev.read_edid(&mut edid) {
        let e = Edid::new(&edid[..128]).expect("valid EDID");
        let m = e.preferred_mode().expect("a detailed timing");
        println!(
            "EDID: {} bytes, {}, preferred {}x{}@{}",
            n,
            e.monitor_name()
                .and_then(|t| t.as_str().map(str::to_owned))
                .unwrap_or_default(),
            m.hdisplay,
            m.vdisplay,
            m.vrefresh()
        );
    }
    let (width, height) = dev.preferred_mode();
    let l = dev.set_mode(width, height).expect("set_mode");
    dev.set_format(DRM_FORMAT_XRGB8888).expect("format");
    dev.blank(false);
    println!(
        "mode {}x{} stride {} virtual height {} ({} pages)",
        l.xres,
        l.yres,
        l.stride,
        l.yres_virtual,
        l.pages()
    );
    let g = dev.scanout_geometry().expect("geometry");
    let glyph = [0x18u8, 0x3c, 0x66, 0x66, 0x7e, 0x66, 0x66, 0x00];
    sim.with_device(|m, _| {
        let mut s = Surface::new(m.vram_mut(), g).expect("surface");
        let bars = [
            Rgb::new(255, 255, 255),
            Rgb::new(255, 255, 0),
            Rgb::new(0, 255, 255),
            Rgb::new(0, 255, 0),
            Rgb::new(255, 0, 255),
            Rgb::new(255, 0, 0),
            Rgb::new(0, 0, 255),
            Rgb::new(0, 0, 0),
        ];
        let bw = g.width() / 8;
        for (i, c) in bars.iter().enumerate() {
            let px = c.pack(g.format()).expect("rgb");
            s.fill(
                Rect::new((i as u32 * bw).cast_signed(), 0, bw, g.height()),
                px,
                Rop::Copy,
            );
        }
        let img = MonoImage {
            width: 8,
            height: 8,
            data: &glyph,
        };
        s.blit_mono(8, 8, &img, 0x00ff_ffff, 0).expect("glyph");
    });
    let f = sim.with_device(|m, _| m.scanout().expect("scanout"));
    println!(
        "frame {}x{} checksum {:#018x}",
        f.width,
        f.height,
        f.checksum()
    );
    dev.flip(1).expect("flip");
    let f1 = sim.with_device(|m, _| m.scanout().expect("scanout"));
    println!(
        "after flip to page 1: checksum {:#018x} (blank page)",
        f1.checksum()
    );
    dev.flip(0).expect("flip back");
}
