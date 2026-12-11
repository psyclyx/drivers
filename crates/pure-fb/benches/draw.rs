//! The data path is memory bandwidth: each operation on a 1920x1080
//! surface against the naive per-pixel loop a driver would otherwise write
//! (`pixel`/`put_pixel` per pixel, every access bounds-checked and the
//! format dispatched per pixel).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_fb::{Format, Geometry, MonoImage, Rect, Rop, Surface};

const W: u32 = 1920;
const H: u32 = 1080;

fn buf(f: Format) -> (Vec<u8>, Geometry) {
    let g = Geometry::packed(W, H, f).unwrap();
    (vec![0x5au8; g.size()], g)
}

/// The per-pixel baseline for a fill.
#[inline(never)]
fn naive_fill(s: &mut Surface<'_>, r: Rect, px: u32) {
    for y in r.y1..r.y2 {
        for x in r.x1..r.x2 {
            s.put_pixel(x.cast_unsigned(), y.cast_unsigned(), px);
        }
    }
}

/// The per-pixel baseline for a converting blit.
#[inline(never)]
fn naive_convert(dst: &mut Surface<'_>, src: &pure_fb::SurfaceRef<'_>) {
    let f = dst.geometry().format();
    for y in 0..H {
        for x in 0..W {
            let v = src.pixel(x, y).unwrap();
            dst.put_pixel(x, y, f.from_xrgb8888(v).unwrap());
        }
    }
}

/// The per-pixel baseline for a 1-bit glyph blit.
#[inline(never)]
fn naive_mono(s: &mut Surface<'_>, x0: u32, y0: u32, img: &MonoImage<'_>, fg: u32, bg: u32) {
    for y in 0..img.height {
        for x in 0..img.width {
            s.put_pixel(x0 + x, y0 + y, if img.bit(x, y) { fg } else { bg });
        }
    }
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("fb");
    let full = Rect::from_size(W, H);

    for f in [Format::Xrgb8888, Format::Rgb888, Format::Rgb565] {
        let (mut b, geom) = buf(f);
        g.throughput(Throughput::Bytes(geom.size() as u64));
        g.bench_function(format!("fill_1080p_{f:?}"), |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| s.fill(black_box(full), black_box(0x0012_3456), Rop::Copy));
        });
        g.bench_function(format!("fill_1080p_{f:?}_naive"), |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| naive_fill(&mut s, black_box(full), black_box(0x0012_3456)));
        });
    }

    {
        let (mut b, geom) = buf(Format::Xrgb8888);
        g.throughput(Throughput::Bytes(geom.size() as u64));
        g.bench_function("xor_1080p_Xrgb8888", |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| s.fill(black_box(full), black_box(0x00ff_ffff), Rop::Xor));
        });
        // fbcon's scroll: move everything up one 16-line text row.
        g.bench_function("scroll_1080p_Xrgb8888", |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| s.copy_area(black_box(Rect::new(0, 16, W, H - 16)), 0, 0));
        });
    }

    {
        let (sb, sg) = buf(Format::Xrgb8888);
        let src = pure_fb::SurfaceRef::new(&sb, sg).unwrap();
        for f in [
            Format::Xrgb8888,
            Format::Rgb565,
            Format::Bgrx8888,
            Format::Rgb888,
        ] {
            let (mut db, dg) = buf(f);
            g.throughput(Throughput::Bytes(sg.size() as u64));
            g.bench_function(format!("blit_1080p_to_{f:?}"), |bn| {
                let mut d = Surface::new(&mut db, dg).unwrap();
                bn.iter(|| d.blit_damage(black_box(&src), full).unwrap());
            });
            if f != Format::Xrgb8888 {
                g.bench_function(format!("blit_1080p_to_{f:?}_naive"), |bn| {
                    let mut d = Surface::new(&mut db, dg).unwrap();
                    bn.iter(|| naive_convert(&mut d, black_box(&src)));
                });
            }
        }
    }

    {
        // A line of 8x16 glyphs across the screen.
        let glyph = [
            0x18u8, 0x3c, 0x66, 0xc3, 0xff, 0xc3, 0xc3, 0x00, 0x7e, 0x81, 0xa5, 0x81, 0xbd, 0x99,
            0x81, 0x7e,
        ];
        let img = MonoImage {
            width: 8,
            height: 16,
            data: &glyph,
        };
        let (mut b, geom) = buf(Format::Xrgb8888);
        g.throughput(Throughput::Bytes(u64::from(W) * 16 * 4));
        g.bench_function("glyph_row_1080p_Xrgb8888", |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| {
                for col in 0..W / 8 {
                    s.blit_mono((col * 8).cast_signed(), 0, black_box(&img), 0x00aa_aaaa, 0)
                        .unwrap();
                }
            });
        });
        g.bench_function("glyph_row_1080p_Xrgb8888_naive", |bn| {
            let mut s = Surface::new(&mut b, geom).unwrap();
            bn.iter(|| {
                for col in 0..W / 8 {
                    naive_mono(&mut s, col * 8, 0, black_box(&img), 0x00aa_aaaa, 0);
                }
            });
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
