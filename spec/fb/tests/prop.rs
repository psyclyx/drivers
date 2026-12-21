//! Property tests: every drawing operation against a per-pixel model on
//! random geometries (any format, padded strides, rectangles hanging off
//! every edge), the Linux pixel conversions against the generic channel
//! model, rectangle algebra, and the EDID detailed-timing decoder against
//! an encoder.

#![allow(
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::cast_possible_truncation
)]

use fb::edid::{self, Descriptor, Edid, Mode};
use fb::{Format, Geometry, MonoImage, Rect, Rgb, Rop, Surface, SurfaceRef};
use proptest::prelude::*;

fn any_format() -> impl Strategy<Value = Format> {
    prop::sample::select(Format::ALL.to_vec())
}

/// A geometry up to 40x24 with up to 9 bytes of line padding, and bytes to
/// back it (random, so untouched bytes are checked too).
fn any_surface() -> impl Strategy<Value = (Geometry, Vec<u8>)> {
    (1u32..40, 1u32..24, 0u32..10, any_format()).prop_flat_map(|(w, h, pad, f)| {
        let g = Geometry::new(w, h, w * f.cpp() as u32 + pad, f).unwrap();
        (Just(g), prop::collection::vec(any::<u8>(), g.size()))
    })
}

fn any_rect() -> impl Strategy<Value = Rect> {
    (-10i32..50, -10i32..30, 0u32..60, 0u32..40).prop_map(|(x, y, w, h)| Rect::new(x, y, w, h))
}

fn mask(f: Format) -> u32 {
    if f.cpp() == 4 {
        u32::MAX
    } else {
        (1u32 << (8 * f.cpp())) - 1
    }
}

/// Every pixel of a surface, row-major.
fn pixels(s: &SurfaceRef<'_>) -> Vec<u32> {
    let g = s.geometry();
    (0..g.height())
        .flat_map(|y| (0..g.width()).map(move |x| (x, y)))
        .map(|(x, y)| s.pixel(x, y).unwrap())
        .collect()
}

/// The padding bytes between lines and after the last line.
fn padding(g: &Geometry, b: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    for y in 0..g.height() as usize {
        let start = y * g.stride() as usize + g.line_bytes();
        out.extend_from_slice(&b[start..(y + 1) * g.stride() as usize]);
    }
    out.extend_from_slice(&b[g.size()..]);
    out
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    fn fill_matches_model((g, mut b) in any_surface(), r in any_rect(), px in any::<u32>(), xor in any::<bool>()) {
        let before = b.clone();
        let rop = if xor { Rop::Xor } else { Rop::Copy };
        let px = px & mask(g.format());
        let want: Vec<u32> = {
            let s = SurfaceRef::new(&before, g).unwrap();
            (0..g.height()).flat_map(|y| (0..g.width()).map(move |x| (x, y))).map(|(x, y)| {
                let old = s.pixel(x, y).unwrap();
                if r.contains(x as i32, y as i32) {
                    if xor { old ^ px } else { px }
                } else {
                    old
                }
            }).collect()
        };
        let mut s = Surface::new(&mut b, g).unwrap();
        let done = s.fill(r, px, rop);
        prop_assert_eq!(done, r.intersect(&g.bounds()));
        prop_assert_eq!(pixels(&s.as_ref()), want);
        prop_assert_eq!(padding(&g, &b), padding(&g, &before));
    }

    #[test]
    fn copy_area_matches_model((g, mut b) in any_surface(), r in any_rect(), dx in -10i32..50, dy in -10i32..30) {
        let before = b.clone();
        let old = SurfaceRef::new(&before, g).unwrap();
        // The model: every destination pixel whose source lies inside both
        // the rectangle and the surface takes the source's old value.
        let (sx, sy) = (dx - r.x1, dy - r.y1);
        let want: Vec<u32> = (0..g.height()).flat_map(|y| (0..g.width()).map(move |x| (x, y))).map(|(x, y)| {
            let (fx, fy) = (x as i32 - sx, y as i32 - sy);
            if r.contains(fx, fy) && g.bounds().contains(fx, fy) {
                old.pixel(fx as u32, fy as u32).unwrap()
            } else {
                old.pixel(x, y).unwrap()
            }
        }).collect();
        let mut s = Surface::new(&mut b, g).unwrap();
        s.copy_area(r, dx, dy);
        prop_assert_eq!(pixels(&s.as_ref()), want);
        prop_assert_eq!(padding(&g, &b), padding(&g, &before));
    }

    #[test]
    fn blit_mono_matches_model(
        (g, mut b) in any_surface(),
        (iw, ih) in (1u32..30, 1u32..20),
        bits in prop::collection::vec(any::<u8>(), 4 * 20),
        dx in -15i32..45, dy in -10i32..30,
        fg in any::<u32>(), bg in any::<u32>(),
    ) {
        let (fg, bg) = (fg & mask(g.format()), bg & mask(g.format()));
        let img = MonoImage { width: iw, height: ih, data: &bits };
        let before = b.clone();
        let old = SurfaceRef::new(&before, g).unwrap();
        let want: Vec<u32> = (0..g.height()).flat_map(|y| (0..g.width()).map(move |x| (x, y))).map(|(x, y)| {
            let (ix, iy) = (x as i32 - dx, y as i32 - dy);
            if ix >= 0 && iy >= 0 && (ix as u32) < iw && (iy as u32) < ih {
                if img.bit(ix as u32, iy as u32) { fg } else { bg }
            } else {
                old.pixel(x, y).unwrap()
            }
        }).collect();
        let mut s = Surface::new(&mut b, g).unwrap();
        s.blit_mono(dx, dy, &img, fg, bg).unwrap();
        prop_assert_eq!(pixels(&s.as_ref()), want);
    }

    #[test]
    fn blit_converts_like_linux(
        (sg, sb) in (1u32..40, 1u32..24, 0u32..3).prop_flat_map(|(w, h, pad)| {
            let g = Geometry::new(w, h, w * 4 + pad * 4, Format::Xrgb8888).unwrap();
            (Just(g), prop::collection::vec(any::<u8>(), g.size()))
        }),
        (dg, mut db) in any_surface(),
        r in any_rect(), dx in -10i32..50, dy in -10i32..30,
    ) {
        let src = SurfaceRef::new(&sb, sg).unwrap();
        let to = dg.format();
        let before = db.clone();
        let old = SurfaceRef::new(&before, dg).unwrap();
        let mut d = Surface::new(&mut db, dg).unwrap();
        let res = d.blit(dx, dy, &src, r);
        if to.from_xrgb8888(0).is_none() {
            prop_assert!(res.is_err());
            return Ok(());
        }
        let (ox, oy) = (dx - r.x1, dy - r.y1);
        let want: Vec<u32> = (0..dg.height()).flat_map(|y| (0..dg.width()).map(move |x| (x, y))).map(|(x, y)| {
            let (fx, fy) = (x as i32 - ox, y as i32 - oy);
            if r.contains(fx, fy) && sg.bounds().contains(fx, fy) {
                to.from_xrgb8888(src.pixel(fx as u32, fy as u32).unwrap()).unwrap() & mask(to)
            } else {
                old.pixel(x, y).unwrap()
            }
        }).collect();
        prop_assert!(res.is_ok());
        prop_assert_eq!(pixels(&d.as_ref()), want);
    }

    #[test]
    fn same_format_blit_is_memcpy((g, b) in any_surface(), r in any_rect()) {
        let src = SurfaceRef::new(&b, g).unwrap();
        let mut out = vec![0u8; g.size()];
        let mut d = Surface::new(&mut out, g).unwrap();
        d.blit_damage(&src, r).unwrap();
        for y in 0..g.height() {
            for x in 0..g.width() {
                let inside = r.contains(x as i32, y as i32);
                prop_assert_eq!(d.pixel(x, y).unwrap(), if inside { src.pixel(x, y).unwrap() } else { 0 });
            }
        }
    }

    #[test]
    fn conversions_match_channel_model(pix in any::<u32>(), f in any_format()) {
        if let Some(v) = f.from_xrgb8888(pix) {
            let model = Rgb::from_xrgb8888(pix).pack(f).unwrap();
            let keep = !f.info().filler_mask();
            prop_assert_eq!(v & keep, model & keep);
        }
    }

    #[test]
    fn eight_bit_formats_roundtrip(r in any::<u8>(), g in any::<u8>(), b in any::<u8>(), f in any_format()) {
        let info = f.info();
        if !info.indexed && f != Format::R8 && info.red.len >= 8 && info.green.len >= 8 && info.blue.len >= 8 {
            let c = Rgb::new(r, g, b);
            prop_assert_eq!(f.unpack(c.pack(f).unwrap()), Some(c));
        }
    }

    #[test]
    fn geometry_offsets_in_bounds(w in any::<u32>(), h in any::<u32>(), stride in any::<u32>(), f in any_format(), fx in 0.0f64..1.0, fy in 0.0f64..1.0) {
        if let Ok(g) = Geometry::new(w, h, stride, f) {
            let x = ((f64::from(w) * fx) as u32).min(w - 1);
            let y = ((f64::from(h) * fy) as u32).min(h - 1);
            for (x, y) in [(x, y), (w - 1, h - 1), (0, 0)] {
                prop_assert!(g.offset(x, y) as u64 + f.cpp() as u64 <= g.size() as u64);
            }
            prop_assert_eq!(g.size() as u64, u64::from(h) * u64::from(stride));
        } else {
            let fits = w > 0 && h > 0 && u64::from(stride) >= f.min_pitch(w)
                && isize::try_from(u64::from(h) * u64::from(stride)).is_ok();
            prop_assert!(!fits);
        }
    }

    #[test]
    fn rect_algebra(a in any_rect(), b in any_rect(), x in -12i32..60, y in -12i32..45) {
        let both = a.contains(x, y) && b.contains(x, y);
        prop_assert_eq!(a.intersect(&b).is_some_and(|r| r.contains(x, y)), both);
        if a.contains(x, y) || b.contains(x, y) {
            prop_assert!(a.union(&b).contains(x, y));
        }
        prop_assert_eq!(a.intersect(&b), b.intersect(&a));
    }

    #[test]
    fn detailed_timing_roundtrip(
        ha in 64u16..4096, hb in 1u16..4096, va in 64u16..4096, vb in 1u16..4096,
        hso in 0u16..1024, hsw in 1u16..1024, vso in 0u16..16, vsw in 1u16..16,
        clk in 1u16..=u16::MAX, wmm in 0u16..4096, hmm in 0u16..4096, interlace in any::<bool>(),
    ) {
        let d = encode_dtd(ha, hb, va, vb, hso, hsw, vso, vsw, clk, wmm, hmm, interlace);
        let m = edid::decode_detailed(&d).unwrap();
        prop_assert!(m.valid_raster());
        let mut variant = m;
        variant.hsync_start = variant.hdisplay;
        variant.vsync_end = variant.vtotal;
        prop_assert!(variant.valid_raster());
        variant.hsync_end = variant.hdisplay;
        prop_assert!(!variant.valid_raster());
        variant = m;
        variant.vtotal = variant.vsync_end - 1;
        prop_assert!(!variant.valid_raster());
        variant = m;
        variant.vdisplay = variant.vsync_start + 1;
        prop_assert!(!variant.valid_raster());
        prop_assert_eq!(m.clock_khz, u32::from(clk) * 10);
        prop_assert_eq!((m.hdisplay, m.vdisplay), (ha, va));
        prop_assert_eq!((m.hsync_start, m.hsync_end), (ha + hso, ha + hso + hsw));
        prop_assert_eq!((m.vsync_start, m.vsync_end), (va + vso, va + vso + vsw));
        let fix = |total: u16, end: u16| if end > total { end + 1 } else { total };
        prop_assert_eq!(m.htotal, fix(ha + hb, ha + hso + hsw));
        prop_assert_eq!(m.vtotal, fix(va + vb, va + vso + vsw));
        prop_assert_eq!((m.width_mm, m.height_mm, m.interlace), (wmm, hmm, interlace));
        let mut block = base_block();
        block[0x36..0x48].copy_from_slice(&d);
        fix_checksum(&mut block);
        let e = Edid::new(&block[..]).unwrap();
        prop_assert_eq!(e.preferred_mode(), Some(m));
        prop_assert!(matches!(e.descriptor(0), Some(Descriptor::Timing(Some(_)))));
    }

    #[test]
    fn any_block_decodes_without_panicking(bytes in prop::collection::vec(any::<u8>(), 128)) {
        let mut b = bytes;
        b[..8].copy_from_slice(&edid::HEADER);
        let e = Edid::new_unchecked(&b[..]).unwrap();
        let _ = (e.preferred_mode(), e.monitor_name(), e.manufacturer(), e.version());
        for i in 0..8 {
            if let Some(t) = e.standard_timing(i) {
                prop_assert!(t.vsize <= t.hsize);
            }
        }
        for i in 0..4 {
            if let Some(Descriptor::Timing(Some(Mode { hsync_end, htotal, vsync_end, vtotal, .. }))) = e.descriptor(i) {
                prop_assert!(hsync_end <= htotal && vsync_end <= vtotal);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn encode_dtd(
    ha: u16,
    hb: u16,
    va: u16,
    vb: u16,
    hso: u16,
    hsw: u16,
    vso: u16,
    vsw: u16,
    clk: u16,
    wmm: u16,
    hmm: u16,
    interlace: bool,
) -> [u8; 18] {
    let mut d = [0u8; 18];
    d[0..2].copy_from_slice(&clk.to_le_bytes());
    d[2] = ha as u8;
    d[3] = hb as u8;
    d[4] = (((ha >> 8) as u8) << 4) | ((hb >> 8) as u8);
    d[5] = va as u8;
    d[6] = vb as u8;
    d[7] = (((va >> 8) as u8) << 4) | ((vb >> 8) as u8);
    d[8] = hso as u8;
    d[9] = hsw as u8;
    d[10] = ((vso as u8 & 0xf) << 4) | (vsw as u8 & 0xf);
    d[11] = (((hso >> 8) as u8) << 6)
        | (((hsw >> 8) as u8) << 4)
        | (((vso >> 4) as u8) << 2)
        | ((vsw >> 4) as u8);
    d[12] = wmm as u8;
    d[13] = hmm as u8;
    d[14] = (((wmm >> 8) as u8) << 4) | ((hmm >> 8) as u8);
    d[17] = if interlace { 0x80 } else { 0 } | 0x18;
    d
}

fn base_block() -> [u8; 128] {
    let mut b = [0u8; 128];
    b[..8].copy_from_slice(&edid::HEADER);
    b[0x12] = 1;
    b[0x13] = 4;
    b
}

fn fix_checksum(b: &mut [u8; 128]) {
    let s = b[..127].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    b[127] = 0u8.wrapping_sub(s);
}
