//! The firmware framebuffer has no registers: its "data path" is binding
//! once and then copying damage from a shadow buffer into the mapping.
//! Measured: decoding and validating a `screen_info` (the whole probe), and
//! a full 1080p damage copy from an `XRGB8888` shadow into the bound
//! framebuffer in its native `XRGB8888` and in `RGB565` (a conversion).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_fb::{Format, Geometry, Rect, SurfaceRef};
use pure_simplefb::wire::screen_info::{ScreenInfo, VIDEO_TYPE_EFI};
use pure_simplefb::{Config, Controller};

fn si(format: Format) -> ScreenInfo {
    let i = format.info();
    let stride = 1920 * u16::from(i.cpp);
    ScreenInfo {
        orig_video_is_vga: VIDEO_TYPE_EFI,
        lfb_width: 1920,
        lfb_height: 1080,
        lfb_depth: u16::from(i.cpp) * 8,
        lfb_base: 0x8000_0000,
        lfb_size: u32::from(stride) * 1080,
        lfb_linelength: stride,
        red_size: i.red.len,
        red_pos: i.red.offset,
        green_size: i.green.len,
        green_pos: i.green.offset,
        blue_size: i.blue.len,
        blue_pos: i.blue.offset,
        ..ScreenInfo::default()
    }
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("simplefb");
    let raw = si(Format::Xrgb8888).to_bytes();
    g.throughput(Throughput::Elements(1));
    g.bench_function("bind_screen_info", |b| {
        b.iter(|| {
            let si = ScreenInfo::read(black_box(&raw));
            Controller::new(Config::for_screen_info(&si).unwrap()).unwrap()
        });
    });

    let shadow_g = Geometry::packed(1920, 1080, Format::Xrgb8888).unwrap();
    let shadow = vec![0x37u8; shadow_g.size()];
    let src = SurfaceRef::new(&shadow, shadow_g).unwrap();
    for f in [Format::Xrgb8888, Format::Rgb565] {
        let fb = Controller::new(Config::for_screen_info(&si(f)).unwrap()).unwrap();
        let mut mapping = vec![0u8; fb.map_range().len as usize];
        g.throughput(Throughput::Bytes(shadow_g.size() as u64));
        g.bench_function(format!("damage_1080p_to_{f:?}"), |b| {
            let mut s = fb.surface(&mut mapping).unwrap();
            b.iter(|| {
                s.blit_damage(black_box(&src), Rect::from_size(1920, 1080))
                    .unwrap()
            });
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
