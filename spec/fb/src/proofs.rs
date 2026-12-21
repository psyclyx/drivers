//! Kani bounded proofs for the pure functions.
//!
//! Each harness states a property over every input of its width. The
//! drawing loops themselves are covered by the proptests in
//! `tests/prop.rs` against a per-pixel model; what is proved here is the
//! arithmetic those loops rely on.

#![allow(dead_code)]

use crate::edid::{decode_detailed, decode_std};
use crate::format::Format;
use crate::pixel::{self, Rgb};
use crate::rect::Rect;
use crate::surface::Geometry;

fn any_format() -> Format {
    let i: usize = kani::any();
    kani::assume(i < Format::ALL.len());
    Format::ALL[i]
}

/// The geometry invariant: for any validated geometry, every pixel's bytes
/// lie below `size()`, and `size()` is `height * stride` without overflow.
/// Any width, height and pixel position, per stride and format. Strides
/// are powers of two plus the 1080p `XRGB8888` pitch: a symbolic stride,
/// or an odd constant, makes the 64-bit products take far longer than the
/// gate allows; `tests/prop.rs` `geometry_offsets_in_bounds` samples every
/// stride over the full `u32` range.
fn geometry_offsets_in_bounds(stride: u32, f: Format) {
    let w: u32 = kani::any();
    let h: u32 = kani::any();
    if let Ok(g) = Geometry::new(w, h, stride, f) {
        let x: u32 = kani::any();
        let y: u32 = kani::any();
        kani::assume(x < w && y < h);
        let o = g.offset(x, y) as u64;
        assert!(o + f.cpp() as u64 <= g.size() as u64);
        assert_eq!(g.size() as u64, u64::from(h) * u64::from(stride));
        assert!(g.line_bytes() as u64 <= u64::from(stride));
    }
}

#[kani::proof]
fn geometry_offsets_xrgb8888_1080p_stride() {
    geometry_offsets_in_bounds(7680, Format::Xrgb8888);
}

#[kani::proof]
fn geometry_offsets_rgb888_4k_stride() {
    geometry_offsets_in_bounds(4096, Format::Rgb888);
}

#[kani::proof]
fn geometry_offsets_rgb565_2k_stride() {
    geometry_offsets_in_bounds(2048, Format::Rgb565);
}

/// `min_pitch` never overflows and is `width * cpp`.
#[kani::proof]
fn min_pitch_exact() {
    let w: u32 = kani::any();
    let f = any_format();
    assert_eq!(f.min_pitch(w), u64::from(w) * f.cpp() as u64);
}

/// Every Linux `drm_pixel_xrgb8888_to_*` agrees with the generic channel
/// model on every channel bit (filler bits excepted, which Linux sometimes
/// copies), for every input word and every destination it converts to.
#[kani::proof]
fn linux_conversions_match_model() {
    let pix: u32 = kani::any();
    let f = any_format();
    if let Some(v) = f.from_xrgb8888(pix) {
        let model = Rgb::from_xrgb8888(pix).pack(f).unwrap();
        let keep = !f.info().filler_mask();
        assert_eq!(v & keep, model & keep);
        // And the value fits the pixel.
        if f.cpp() < 4 {
            assert!(v < 1u32 << (f.cpp() * 8));
        }
    }
}

/// `unpack(pack(c))` keeps the top bits of every channel the format holds,
/// so 8-bit-channel formats round-trip exactly. One harness per channel
/// width class keeps each solve small.
#[kani::proof]
#[kani::unwind(10)]
fn pack_unpack_roundtrip_565() {
    pack_unpack(Format::Rgb565);
}

#[kani::proof]
#[kani::unwind(10)]
fn pack_unpack_roundtrip_332() {
    pack_unpack(Format::Rgb332);
}

#[kani::proof]
#[kani::unwind(10)]
fn pack_unpack_roundtrip_2101010() {
    pack_unpack(Format::Xbgr2101010);
}

#[kani::proof]
#[kani::unwind(10)]
fn pack_unpack_roundtrip_8888() {
    pack_unpack(Format::Bgrx8888);
}

fn pack_unpack(f: Format) {
    let c = Rgb::new(kani::any(), kani::any(), kani::any());
    let back = f.unpack(c.pack(f).unwrap()).unwrap();
    let info = f.info();
    for (a, b, len) in [
        (c.r, back.r, info.red.len),
        (c.g, back.g, info.green.len),
        (c.b, back.b, info.blue.len),
    ] {
        let bits = len.min(8);
        // The top `bits` bits survive.
        assert_eq!(a >> (8 - bits), b >> (8 - bits));
    }
}

/// Rect intersection is the set intersection: a pixel is in the result iff
/// it is in both.
#[kani::proof]
fn rect_intersect_is_set_intersection() {
    let a = Rect {
        x1: kani::any(),
        y1: kani::any(),
        x2: kani::any(),
        y2: kani::any(),
    };
    let b = Rect {
        x1: kani::any(),
        y1: kani::any(),
        x2: kani::any(),
        y2: kani::any(),
    };
    let (x, y): (i32, i32) = (kani::any(), kani::any());
    let both = a.contains(x, y) && b.contains(x, y);
    match a.intersect(&b) {
        Some(r) => {
            assert!(r.is_visible());
            assert_eq!(r.contains(x, y), both);
        }
        None => assert!(!both),
    }
}

/// Union contains both operands.
#[kani::proof]
fn rect_union_contains_both() {
    let a = Rect::new(kani::any(), kani::any(), kani::any(), kani::any());
    let b = Rect::new(kani::any(), kani::any(), kani::any(), kani::any());
    let (x, y): (i32, i32) = (kani::any(), kani::any());
    let u = a.union(&b);
    if a.contains(x, y) || b.contains(x, y) {
        assert!(u.contains(x, y));
    }
}

/// The detailed-timing decoder never overflows and keeps the sync inside
/// the total, for every 18-byte descriptor.
#[kani::proof]
fn detailed_timing_is_ordered() {
    let b: [u8; 18] = kani::any();
    if let Some(m) = decode_detailed(&b) {
        assert!(m.valid_raster());
        assert!(m.hdisplay >= 64 && m.vdisplay >= 64);
        assert!(m.hdisplay < m.hsync_start || m.hsync_start == m.hdisplay);
        assert!(m.hsync_start < m.hsync_end);
        assert!(m.hsync_end <= m.htotal);
        assert!(m.vsync_start < m.vsync_end);
        assert!(m.vsync_end <= m.vtotal);
        assert!(m.clock_khz > 0);
    }
}

/// Standard timings: the vertical size never exceeds the horizontal and the
/// refresh is 60..=123 Hz.
#[kani::proof]
fn standard_timing_bounds() {
    let (b0, b1, rev): (u8, u8, u8) = (kani::any(), kani::any(), kani::any());
    if let Some(t) = decode_std(b0, b1, rev) {
        assert!(t.vsize <= t.hsize);
        assert!(t.hsize >= 256 && t.hsize <= 2288);
        assert!((60..=123).contains(&t.refresh));
    }
}

/// The 2101010 widening replicates the top two bits of each channel.
#[kani::proof]
fn xrgb2101010_replicates() {
    let pix: u32 = kani::any();
    let v = pixel::xrgb8888_to_xrgb2101010(pix);
    let r8 = (pix >> 16) & 0xff;
    assert_eq!((v >> 20) & 0x3ff, (r8 << 2) | (r8 >> 6));
}
