//! Invariants of the output tables and image geometry.
use crate::wire::{Image, Kind, Port, Samples, Variant, address};
use csi2::Raw;

fn variant() -> Variant {
    if kani::any() {
        Variant::Full
    } else {
        Variant::Lite
    }
}
fn port() -> Port {
    let n: usize = kani::any();
    kani::assume(n < 17);
    Port::ALL[n]
}

/// No two outputs share a write master, and raw outputs do not share done
/// bits with anything.
#[kani::proof]
fn rows_are_disjoint() {
    let v = variant();
    let (a, b) = (port(), port());
    kani::assume(a != b);
    if let (Some(x), Some(y)) = (v.row(a), v.row(b)) {
        assert_ne!(x.wm, y.wm);
        assert!(x.wm < 28);
        if !matches!(x.kind, Kind::Blob(_)) {
            assert_eq!(x.done & y.done, 0);
        }
    }
}

/// The address words rebuild every 40-bit address.
#[kani::proof]
fn address_round_trip() {
    let bus: u64 = kani::any();
    kani::assume(bus < 1 << 40);
    let [high, low] = address(bus);
    assert_eq!(u64::from(high) << 8 | u64::from(low), bus);
    assert!(low < 256);
}

/// Accepted CSI-2 lines fit their stride and their buffer.
#[kani::proof]
fn packed_lines_fit() {
    let (width, height): (u16, u16) = kani::any();
    let stride: Option<u32> = kani::any();
    let image = Image::Lines {
        width,
        height,
        samples: Samples::Packed(Raw::Bits10),
        stride,
    };
    let row = Variant::Full.row(Port::Rdi0).unwrap();
    if let Ok(w) = image.words(Port::Rdi0, row) {
        assert!(width > 0 && height > 0);
        assert_eq!(w.size >> 16, u32::from(height));
        assert!(w.size & 0xffff >= u32::from(width));
        assert!(w.stride % 16 == 0);
        assert!(w.stride * 8 >= u32::from(width) * 10);
        assert_eq!(w.bytes, w.stride * u32::from(height));
        assert_eq!((w.packer, w.cfg), (12, 1));
    }
}

/// Payload lines are counted in 128-bit words that cover every sample.
#[kani::proof]
fn payload_lines_fit() {
    let (width, bits): (u16, u8) = kani::any();
    kani::assume(bits <= 32);
    let image = Image::Lines {
        width,
        height: 2,
        samples: Samples::Payload { bits },
        stride: None,
    };
    let row = Variant::Lite.row(Port::Rdi3).unwrap();
    let w = image.words(Port::Rdi3, row);
    assert_eq!(w.is_ok(), width > 0 && bits > 0);
    if let Ok(w) = w {
        assert!((w.size & 0xffff) * 128 >= u32::from(width) * u32::from(bits));
        assert_eq!(w.stride, (w.size & 0xffff) * 16);
    }
}
