//! GDC control, scale and DMA layout invariants.
use super::*;
use sbwc::{Compression, Depth, V27};

#[kani::proof]
fn grid_representation() {
    let w: u32 = kani::any();
    let raw = w & 0x00ff_ffff;
    let extended = ((raw << 8).cast_signed() >> 8).cast_unsigned();
    assert_eq!(Grid::valid(w), w == raw || w == extended);
    assert!((-8388608..=8388607).contains(&extended.cast_signed()));
}
#[kani::proof]
fn revisions_have_exact_queue_masks() {
    let id: u32 = kani::any();
    if let Some(r) = Revision::from_raw(id) {
        let cfg = Config::new(r).queue();
        assert_eq!(cfg.version, id);
        assert_eq!(cfg.fatal.intersection(cfg.enabled), cfg.fatal);
        assert_eq!(cfg.fatal.pipeline & 2, 0);
        assert_eq!(cfg.addressing.is_some(), cfg.loader_gate.is_some());
        assert_eq!(r.wide(), id >= 0x1100_0000);
        assert_eq!(cfg.enabled.auxiliary, if r.wide() { 31 } else { 7 });
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn scale_fields_and_center() {
    let input: u32 = kani::any();
    let crop: u32 = kani::any();
    let output: u32 = kani::any();
    let limit = if kani::any() { 12288 } else { 16384 };
    let selection: bool = kani::any();
    let scaled = geometry::axis(input, crop, output, limit, selection);
    let valid = (1..=limit).contains(&input)
        && (1..=input).contains(&crop)
        && (1..=limit).contains(&output)
        && output <= crop * 2;
    assert_eq!(scaled.is_ok(), valid);
    if let Ok(axis) = scaled {
        assert!(axis.shift <= 7 && axis.factor <= 65535);
        assert!(axis.offset % 2 == 0 && axis.offset < 16384);
        if output <= crop {
            assert_eq!(axis.step, 8192);
            let tail = crop - output - 2 * axis.offset;
            assert!(tail < 4);
        } else {
            assert_eq!(axis.offset, 0);
        }
    }
}

#[kani::proof]
fn compression_fields() {
    let c = match kani::any::<u8>() {
        0 => Compression::Bytes64,
        1 => Compression::Bytes96,
        2 => Compression::V27(V27::Quality32),
        3 => Compression::V27(V27::Quality64),
        4 => Compression::V27(V27::Footprint),
        _ => Compression::Lossless32,
    };
    let depth = Depth::from_ten_bit(kani::any());
    let format = Format::compressed(sbwc::Format {
        compression: c,
        depth,
    });
    assert_eq!(format.pixel.packing() == 1, depth == Depth::Ten);
    let control = format.compression_control();
    assert_eq!(control & 3, format.compressor());
    assert_eq!(control & !0xb, 0);
    assert!(format.quality() < 4);
    assert_eq!(
        control & 8 != 0,
        matches!(c, Compression::V27(V27::Quality64 | V27::Footprint))
    );
}

#[kani::proof]
#[kani::unwind(5)]
fn split_plane_packing() {
    let width: u32 = kani::any();
    let height: u32 = kani::any();
    let f = Format::new(if kani::any() {
        Pixel::S10b422
    } else {
        Pixel::S10b420Vu
    });
    let layout = f.layout(Revision::V11, width, height);
    let valid = (96..=16384).contains(&width)
        && (64..=12288).contains(&height)
        && width % 4 == 0
        && height % 2 == 0;
    assert_eq!(layout.is_ok(), valid);
    if let Ok(l) = layout {
        assert_eq!(l.offsets[0], 0);
        assert_eq!(l.offsets[2], l.bytes[0]);
        assert_eq!(l.offsets[1], l.offsets[2] + l.bytes[2]);
        assert_eq!(l.offsets[3], l.offsets[1] + l.bytes[1]);
        assert_eq!(l.total, l.offsets[3] + l.bytes[3]);
        assert!(l.pitch[0] >= width && l.pitch[2] >= width / 4);
        assert_eq!(l.pitch[0], l.pitch[1]);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn padded_mono_size() {
    let width: u32 = kani::any();
    let height: u32 = kani::any();
    let mut f = Format::new(Pixel::Gray8);
    f.pitch[0] = kani::any();
    if let Ok(l) = f.layout(Revision::V10Evt0, width, height) {
        assert!(width >= 96 && height <= 8192);
        assert!(l.pitch[0] >= width && l.pitch[0] < (1 << 19) && l.pitch[0] % 16 == 0);
        assert_eq!(l.bytes[0], l.total);
        assert_eq!(l.bytes[1] | l.bytes[2] | l.bytes[3], 0);
        assert_eq!(
            u64::from(l.total),
            u64::from(l.pitch[0]) * u64::from(height)
        );
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn upscale_range() {
    let crop = u32::from(kani::any::<u16>());
    let out = u32::from(kani::any::<u16>());
    kani::assume(crop != 0 && crop <= 16384 && out > crop && out <= crop * 2 && out <= 16384);
    let scaled = geometry::axis(16384, crop, out, 16384, false).unwrap();
    assert!(scaled.step >= 4096 && scaled.step < 8192);
    assert_eq!(scaled.offset, 0);
}
