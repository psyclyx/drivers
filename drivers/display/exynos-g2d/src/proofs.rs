//! Symbolic bounds for the command compiler and job manager.
use crate::{
    Family, Pixel, Priority, Scale, Vote,
    power::bucket,
    program::{aligned, rotation},
    queue::header,
    regs::{BYTES, PAIRS},
};
use scanout::Transform;

#[kani::proof]
fn layout_and_layer_mask() {
    let index: u8 = kani::any();
    let f = match kani::any::<u8>() {
        0 => Family::Gs101,
        1 => Family::Gs201,
        _ => Family::Zuma,
    };
    let i = usize::from(index);
    let Some(base) = f.source(i) else {
        assert!(i >= f.layers());
        return;
    };
    assert!((0x200..=0x700).contains(&base) && base & 255 == 0);
    assert!((base >> 8) as usize == i + 2 + f.first());
    assert!((1u32 << (i + f.first())) <= 32);
}

#[kani::proof]
fn pixel_fields() {
    let raw: u32 = kani::any();
    if let Some(pixel) = Pixel::from_raw(raw) {
        assert!(pixel as u32 == raw);
        assert!(raw & !0x130f_ffff == 0);
        assert!((12..=32).contains(&pixel.bits()));
        assert!(!pixel.p10() || pixel.yuv());
    }
}

#[kani::proof]
fn slot_priority_are_disjoint() {
    let slot: u8 = kani::any();
    kani::assume(slot < 16);
    let p = Priority::from_raw(kani::any::<u32>() & 3).unwrap();
    let packed = header(usize::from(slot), p);
    assert!(packed & 15 == u32::from(slot));
    assert!(packed >> 4 == p as u32);
}

#[kani::proof]
fn list_partition() {
    let n: usize = kani::any();
    let slot: u8 = kani::any();
    kani::assume(slot < 16);
    let Some(k) = aligned(n) else {
        assert!(n == 0 || n > PAIRS);
        return;
    };
    assert!(k % 8 == 0 && k >= n && k - n < 8);
    let start = usize::from(slot) * BYTES;
    assert!(start + k * 8 <= start + BYTES);
    assert!(start + BYTES <= 16 * BYTES);
}

#[kani::proof]
fn scaled_step_and_origin() {
    let from: u16 = kani::any();
    let to: u16 = kani::any();
    let (a, b) = (u32::from(from), u32::from(to));
    let Ok(step) = Scale::step(a, b) else {
        return;
    };
    assert!((8192..=262_144).contains(&step));
    assert!(a <= 4 * b && b <= 8 * a);
    assert!(step < 1 << 30);
}

#[kani::proof]
fn orientation_preserves_flips() {
    let t = Transform {
        rotate: kani::any(),
        reflect_x: kani::any(),
        reflect_y: kani::any(),
    };
    let v = rotation(t);
    assert!(v & !0x31 == 0);
    assert!((v & 1 != 0) == t.rotate);
    assert!((v & if t.rotate { 32 } else { 16 } != 0) == t.reflect_x);
    assert!((v & if t.rotate { 16 } else { 32 } != 0) == t.reflect_y);
}

#[kani::proof]
fn performance_index() {
    let ratio: u64 = kani::any();
    let n = bucket(ratio);
    assert!(n < 6);
    assert!((n == 1) == (ratio == 1024));
    assert!((n == 5) == (ratio <= 64));
}

#[kani::proof]
fn peak_bandwidth_never_wraps() {
    let (read, write): (u64, u64) = kani::any();
    let vote = Vote {
        read,
        write,
        ..Vote::IDLE
    };
    let traffic = vote.traffic();
    assert_eq!(
        (traffic.read, traffic.write, traffic.peak, traffic.rt),
        (read, write, vote.peak(), 0)
    );
    assert!(vote.peak() >= read.min(write));
    assert!(vote.peak() <= read.max(write));
    assert!(u128::from(vote.peak()) == (u128::from(read) + u128::from(write)).div_ceil(2));
}
#[kani::proof]
fn sbwc_extent_bounds() {
    let width: u16 = kani::any();
    let height: u16 = kani::any();
    kani::assume((1..=8192).contains(&width) && (1..=8192).contains(&height));
    let w = u32::from(width);
    let h = u32::from(height);
    let image = sbwc::Layout::new(
        sbwc::Format::lossless(sbwc::Depth::Ten, false),
        w,
        h,
        sbwc::Sampling::Yuv420,
        8,
        sbwc::Padding::Guarded,
    )
    .unwrap();
    let y = image.planes[0];
    assert!(y.pitch.header < 1 << 14 && y.pitch.payload < 1 << 16);
    assert!(2 * y.bytes().unwrap() < 1 << 28);
}

#[kani::proof]
fn command_address_partition() {
    let base: u32 = kani::any();
    let slot: u8 = kani::any();
    kani::assume(slot < 16);
    kani::assume(base & 63 == 0 && base <= u32::MAX - (16 * BYTES as u32 - 1));
    let start = base + u32::from(slot) * BYTES as u32;
    assert!(start & 63 == 0);
    assert!(start + (BYTES as u32 - 1) >= base);
}

#[kani::proof]
fn secure_sources_cannot_write_an_ordinary_target() {
    let family = if kani::any() {
        crate::Family::Zuma
    } else {
        crate::Family::Gs201
    };
    let secure: u32 = kani::any();
    let target: bool = kani::any();
    let mask = crate::security::mask(family, secure, target);
    assert_eq!(
        mask.is_ok(),
        secure < 1 << family.layers() && (secure == 0 || target)
    );
    if let Ok(word) = mask {
        assert_eq!(word >> 24, u32::from(target));
        assert_eq!(word & 0xff_ffff, secure << family.first());
    }
}
