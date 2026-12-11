//! The driver, `pure_fb`, the firmware model and the simulator compiled to
//! WebAssembly: firmware leaves a GOP framebuffer, the EFI stub's
//! `screen_info` is derived from it, `efidrm`'s rules bind it, the sysfb
//! path agrees, and a test pattern drawn through the binding is what the
//! panel shows.
//!
//! ```text
//! cargo build -p pure-simplefb-model --example simplefb_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/simplefb_wasm_demo.wasm
//! ```

use pure_fb::{Format, Rect, Rgb, Rop};
use pure_simplefb::{Config, Controller, GopMode, sysfb};
use pure_simplefb_model::{FirmwareFb, ModelConfig};

fn main() {
    for format in [Format::Xrgb8888, Format::Rgb565, Format::Xrgb2101010] {
        let cpp = format.cpp() as u32;
        let mut fw = FirmwareFb::new(ModelConfig {
            width: 800,
            height: 600,
            stride: 800 * cpp,
            format,
            ..ModelConfig::default()
        });
        let (info, base, size) = fw.gop();
        let si = GopMode::read(&info, base, size)
            .screen_info()
            .expect("a linear framebuffer");
        let fb =
            Controller::new(Config::for_screen_info(&si).expect("efidrm binds it")).expect("fits");
        let pd = sysfb::parse_mode(&si);
        println!(
            "{}: {}x{} stride {} map {:#x}+{:#x}; sysfb simple-framebuffer format {:?}",
            format.fourcc(),
            fb.geometry().width(),
            fb.geometry().height(),
            fb.geometry().stride(),
            fb.map_range().start,
            fb.map_range().len,
            pd.map(|p| p.format)
        );
        let g = *fb.geometry();
        {
            let len = fb.map_range().len as usize;
            let mut s = fb.surface(&mut fw.memory_mut()[..len]).expect("surface");
            for (i, c) in [
                Rgb::new(255, 0, 0),
                Rgb::new(0, 255, 0),
                Rgb::new(0, 0, 255),
            ]
            .iter()
            .enumerate()
            {
                let px = c.pack(g.format()).expect("direct colour");
                s.fill(
                    Rect::new(0, (i as u32 * 200).cast_signed(), 800, 200),
                    px,
                    Rop::Copy,
                );
            }
        }
        let shown = fw.scanout();
        println!(
            "  panel: top {:#08x}, middle {:#08x}, bottom {:#08x}",
            shown[0],
            shown[300 * 800],
            shown[599 * 800]
        );
    }
}
