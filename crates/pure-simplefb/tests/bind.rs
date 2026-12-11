//! Binding scenarios: EFI GOP (BGR, RGB, bit-mask), VESA, device tree,
//! and the sysfb `screen_info` → `simple-framebuffer` conversion, each
//! drawn into and read back from the panel.

#![allow(clippy::cast_possible_wrap)]

mod common;

use common::*;
use pure_fb::{Format, Rect, Rgb, Rop};
use pure_simplefb::wire::screen_info::{VIDEO_TYPE_EFI, VIDEO_TYPE_VLFB};
use pure_simplefb::{Config, Controller, MemRange, Source, sysfb};
use pure_simplefb_model::{Firmware, ModelConfig};

fn paint_and_check(sim: &S, fb: &Controller) {
    let g = *fb.geometry();
    let colours = [
        Rgb::new(255, 0, 0),
        Rgb::new(0, 255, 0),
        Rgb::new(0, 0, 255),
        Rgb::new(255, 255, 255),
    ];
    draw(sim, fb, |s| {
        let qw = g.width() / 4;
        for (i, c) in colours.iter().enumerate() {
            let px = c.pack(g.format()).unwrap();
            s.fill(
                Rect::new((i as u32 * qw) as i32, 0, qw, g.height()),
                px,
                Rop::Copy,
            );
        }
    });
    let shown = sim.with_device(|m, _| m.scanout());
    let w = g.width() as usize;
    for (i, c) in colours.iter().enumerate() {
        let x = i * (w / 4) + 1;
        assert_eq!(shown[x], c.to_xrgb8888(), "{:?} quarter {i}", g.format());
        assert_eq!(shown[(g.height() as usize - 1) * w + x], c.to_xrgb8888());
    }
}

#[test]
fn efi_gop_bgr_binds_xrgb8888() {
    let sim = world(ModelConfig::default());
    let si = screen_info(&sim);
    assert_eq!(si.video_type(), VIDEO_TYPE_EFI);
    // The EFI stub's translation of the GOP mode agrees with what firmware
    // left in screen_info (the stub also sets lfb_size to the visible size).
    let from_gop = gop_screen_info(&sim).unwrap();
    assert_eq!(from_gop.pixel_format(), si.pixel_format());
    assert_eq!(from_gop.lfb_linelength, si.lfb_linelength);
    let fb = bind_si(&sim).unwrap();
    assert_eq!(fb.config().source, Source::Efi);
    assert_eq!(fb.geometry().format(), Format::Xrgb8888);
    assert_eq!(
        (fb.geometry().width(), fb.geometry().stride()),
        (1024, 4096)
    );
    assert_eq!(fb.map_range(), MemRange::new(0x8000_0000, 4096 * 768));
    paint_and_check(&sim, &fb);
}

#[test]
fn efi_gop_rgb_and_bitmask_formats() {
    for f in [
        Format::Xbgr8888,
        Format::Rgb565,
        Format::Xrgb1555,
        Format::Rgb888,
        Format::Xrgb2101010,
    ] {
        // GOP strides are whole pixels (PixelsPerScanLine).
        let stride = (640 + 16) * f.cpp() as u32;
        let sim = world(ModelConfig {
            width: 640,
            height: 480,
            stride,
            format: f,
            ..ModelConfig::default()
        });
        let si = gop_screen_info(&sim).unwrap();
        let fb = Controller::new(Config::for_screen_info(&si).unwrap()).unwrap();
        assert_eq!(fb.geometry().format(), f);
        assert_eq!(fb.geometry().stride(), stride);
        paint_and_check(&sim, &fb);
    }
}

#[test]
fn vesa_counts_memory_in_64k() {
    let sim = world(ModelConfig {
        firmware: Firmware::Vesa,
        format: Format::Rgb565,
        stride: 2048,
        ..ModelConfig::default()
    });
    let si = screen_info(&sim);
    assert_eq!(si.video_type(), VIDEO_TYPE_VLFB);
    assert_eq!(si.lfb_size(), 4 << 20);
    let fb = bind_si(&sim).unwrap();
    assert_eq!(fb.config().source, Source::Vesa);
    assert_eq!(fb.config().mem.len, 4 << 20);
    paint_and_check(&sim, &fb);
}

#[test]
fn device_tree_binds_every_format_name() {
    for row in &pure_simplefb::wire::SIMPLEFB_FORMATS {
        let sim = world(ModelConfig {
            firmware: Firmware::DeviceTree,
            width: 320,
            height: 200,
            stride: 320 * row.format.cpp() as u32,
            format: row.format,
            ..ModelConfig::default()
        });
        let fb = bind_dt(&sim).unwrap();
        assert_eq!(fb.config().source, Source::SimpleFramebuffer);
        assert_eq!(fb.geometry().format(), row.format, "{}", row.name);
        paint_and_check(&sim, &fb);
    }
}

#[test]
fn sysfb_simplefb_path_agrees_with_efidrm() {
    let sim = world(ModelConfig::default());
    let si = screen_info(&sim);
    let pd = sysfb::parse_mode(&si).unwrap();
    assert_eq!(pd.format, "x8r8g8b8");
    let res = sysfb::create_simplefb(&si, &pd).unwrap();
    // sysfb maps only the visible part, page-aligned.
    assert_eq!(res, MemRange::new(0x8000_0000, 4096 * 768));
    let via_dt = Controller::new(Config::for_platform_data(&pd, res).unwrap()).unwrap();
    let via_si = bind_si(&sim).unwrap();
    assert_eq!(via_dt.geometry(), via_si.geometry());
    assert_eq!(via_dt.map_range(), via_si.map_range());
}

#[test]
fn high_base_survives_the_64bit_capability() {
    let sim = world(ModelConfig {
        base: 0x40_0000_0000,
        ..ModelConfig::default()
    });
    let fb = bind_si(&sim).unwrap();
    assert_eq!(fb.map_range().start, 0x40_0000_0000);
    let si = gop_screen_info(&sim).unwrap();
    assert_eq!(si.lfb_base(), 0x40_0000_0000);
}
