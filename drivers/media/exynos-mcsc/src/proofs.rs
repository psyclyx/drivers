//! Bit and range properties of pure MCSC planning.
use super::*;
use blit::{Rect, Storage};

#[kani::proof]
fn event_banks() {
    let raw = Masks {
        pipeline: kani::any(),
        auxiliary: kani::any(),
        command: kani::any(),
    };
    let layout = if kani::any() {
        events::Layout::V11
    } else {
        events::Layout::WithImageReader
    };
    let flags = layout.decode(raw);
    assert_eq!(
        layout.fatal().intersection(layout.enabled()),
        layout.fatal()
    );
    assert_eq!(flags.faults.pipeline, raw.pipeline & 0x3fff_fc00);
    assert_eq!(flags.faults.command, raw.command & 5);
    let offset = if layout == events::Layout::V11 { 0 } else { 1 };
    let mut mask = u32::from(flags.dma) << 2;
    mask |= u32::from(flags.scaler) << 11;
    mask |= u32::from(flags.post) << 16;
    mask |= u32::from(flags.conversion) << 21;
    mask |= u32::from(flags.color) << 26;
    mask |= u32::from(flags.djag) << 10;
    mask |= u32::from(flags.high_frequency) << 1;
    let all = (mask << offset) | (u32::from(flags.image) << 1) | flags.faults.auxiliary;
    assert_eq!(all, raw.auxiliary & layout.enabled().auxiliary);
}

#[kani::proof]
fn post_extent() {
    let src = u32::from(kani::any::<u16>());
    let dst = u32::from(kani::any::<u16>());
    let align = if kani::any() { 1 } else { 2 };
    kani::assume(src > 0 && dst > 0 && dst % align == 0);
    let result = geometry::intermediate(src, dst, align);
    assert_eq!(result.is_ok(), src <= 256 * dst);
    if let Ok(middle) = result {
        assert_eq!(middle % align, 0);
        assert!(middle >= dst && middle <= 16 * dst);
        assert!(src <= 16 * middle);
        if src <= 4 * dst {
            assert_eq!(middle, dst);
        }
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn ratio_envelope() {
    let src = u32::from(kani::any::<u16>());
    let dst = match kani::any::<u8>() {
        0 => 8,
        1 => 320,
        2 => 2048,
        _ => 8192,
    };
    let result = Axis::new(src, dst);
    assert_eq!(result.is_ok(), src < dst * 256 && src * 25 >= dst);
    if let Ok(axis) = result {
        assert!(axis.filter < 7);
        assert!(axis.step > 0 && axis.step < (1 << 28));
        assert!(axis.phase < (1 << 20));
        assert_eq!(axis.phase != 0, src < dst);
        assert_eq!(axis.filter == 0, src <= dst);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn bchs_fields() {
    let matrix: [i16; 4] = kani::any();
    let (lo, hi): (u16, u16) = kani::any();
    let c = Bchs {
        gain: kani::any(),
        offset: kani::any(),
        chroma: matrix,
        luma_limits: [lo, hi],
        ..Bchs::FULL
    };
    if c.validate().is_ok() {
        assert_eq!(c.gain >> 14, 0);
        assert_eq!(c.offset >> 10, 0);
        assert!(lo <= hi && hi < 1024);
        for g in matrix {
            assert_eq!((g << 1) >> 1, g);
        }
    }
}
#[kani::proof]
fn yuv_selector() {
    let raw: u32 = kani::any();
    if let Some(y) = Yuv::from_raw(raw) {
        let p = Pixel::Yuv(y);
        assert_eq!(p.selector(), raw << 8);
        assert_eq!(p.subsample(), matches!(raw,7..=9|32..=37));
        let valid = raw < 40 && (0xf3_3ff3_03ffu64 >> raw) & 1 != 0;
        assert_eq!(p.rows(64).is_ok(), valid);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn hwfc_totals() {
    let port = if kani::any() { 3 } else { 4 };
    let w = u32::from(kani::any::<u16>()) & !1;
    let h = u32::from(kani::any::<u16>()) & 0x3ffe;
    kani::assume(w >= 8 && h >= 16);
    let Some(y) = Yuv::from_raw(kani::any()) else {
        return;
    };
    let buffer = [Storage::one(0)];
    let o = Output::new(
        port,
        Rect::from_size(w, h),
        w,
        h,
        Format::new(Pixel::Yuv(y)),
        &buffer,
    );
    if let Ok(f) = job::Flow::new(&o) {
        assert_eq!((f.control >> 4) & 63, u32::from(port) * 8);
        assert_eq!(f.control >> 28, u32::from(y.vertical() == 2));
        for i in 0..3 {
            assert!(f.rows[i] < (1 << 15));
            assert!(f.totals[i] < (1 << 28));
            let lines = if i == 0 || y.vertical() == 1 {
                h
            } else {
                h / 2
            };
            assert_eq!(f.totals[i], f.rows[i] * lines);
        }
        assert_eq!(f.rows[0] + f.rows[1] + f.rows[2], w * 2);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn packed_ten_stride() {
    let width = u32::from(kani::any::<u16>());
    let height = u32::from(kani::any::<u16>());
    let format = Format::new(Pixel::Yuv(Yuv::Nv12Packed10));
    if let Ok(l) = format.layout(0, width, height) {
        assert_eq!(width % 4, 0);
        assert_eq!(l.pitch[0], l.pitch[1]);
        assert!(l.pitch[0] * 4 >= width * 5);
        assert_eq!(l.pitch[1] & 15, 0);
        assert_eq!(l.bytes[1], l.bytes[0] / 2);
        assert_eq!(l.offsets[1], l.bytes[0]);
        assert_eq!(l.total, l.bytes[0] + l.bytes[1]);
    }
}
