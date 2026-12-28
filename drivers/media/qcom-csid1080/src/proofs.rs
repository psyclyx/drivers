//! Invariants of the path tables and register words.
use crate::wire::{Config, Crop, Output, Path, Source, Stream, Variant};
use csi2::{DataType, Lanes, PacketId, Phy, Raw};

fn variant() -> Variant {
    if kani::any() {
        Variant::Full
    } else {
        Variant::Lite
    }
}
fn path() -> Path {
    let n: usize = kani::any();
    kani::assume(n < 9);
    Path::ALL[n]
}

/// No two paths of a variant share registers, summary or update bits.
#[kani::proof]
fn rows_are_disjoint() {
    let v = variant();
    let (a, b) = (path(), path());
    kani::assume(a != b);
    if let (Some(x), Some(y)) = (v.row(a), v.row(b)) {
        assert_eq!(x.top & y.top, 0);
        assert_eq!(x.update & y.update, 0);
        assert!(x.base.abs_diff(y.base) >= 0x200);
        assert!(x.irq.abs_diff(y.irq) >= 0x10);
    }
}

/// A crop word is accepted exactly when the window fits, and keeps it.
#[kani::proof]
fn crop_words() {
    let c = Crop {
        left: kani::any(),
        top: kani::any(),
        width: kani::any(),
        height: kani::any(),
    };
    let fits = |first: u16, len: u16| {
        len > 0 && first < 0x4000 && u32::from(first) + u32::from(len) <= 0x1_0000
    };
    let words = c.words();
    assert_eq!(
        words.is_ok(),
        fits(c.left, c.width) && fits(c.top, c.height)
    );
    if let Ok([h, v]) = words {
        assert_eq!(h & 0xffff, u32::from(c.left));
        assert_eq!((h >> 16) - (h & 0xffff) + 1, u32::from(c.width));
        assert_eq!((v >> 16) - (v & 0xffff) + 1, u32::from(c.height));
    }
}

/// The filter word returns the channel and type it was built from.
#[kani::proof]
fn filter_word() {
    let (vc, dt): (u8, u8) = kani::any();
    let id = DataType::new(dt).and_then(|dt| PacketId::new(vc, dt));
    let Some(id) = id else { return };
    let mut s = Stream::new(id, Raw::Bits10);
    s.output = Output::PlainHigh;
    let w = s.program(Path::Rdi0, false);
    assert_eq!(w.is_ok(), vc < 32);
    if let Ok(w) = w {
        assert_eq!((w.cfg0 >> 22) & 0x1f, u32::from(vc));
        assert_eq!((w.cfg0 >> 16) & 0x3f, u32::from(dt));
        assert_eq!((w.cfg0 >> 12) & 15, 2);
        assert_eq!(w.cfg0 >> 31, 1);
        assert_eq!(w.cfg0 & 0x3f, 0x20 | w.cfg0 & 0x1f);
        assert_eq!(w.cfg1, Some(0x1800));
    }
}

/// Source fields stay inside the receiver word and tell PHY and generator
/// apart.
#[kani::proof]
#[kani::unwind(10)]
fn source_word() {
    let n: u8 = kani::any();
    let generator: bool = kani::any();
    let source = if generator {
        Source::Generator(n)
    } else {
        Source::Phy(n)
    };
    let id = PacketId::new(0, Raw::Bits10.dt()).unwrap();
    let cfg = Config::new(
        Variant::Full,
        source,
        Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(),
    )
    .stream(Path::Rdi2, Stream::new(id, Raw::Bits10));
    let plan = cfg.plan();
    assert_eq!(plan.is_ok(), n <= if generator { 2 } else { 14 });
    if let Ok(plan) = plan {
        let rx = plan.rx[0];
        assert_eq!((rx >> 27) & 1 == 1, generator);
        assert_eq!((rx >> 24) & 1, 1);
        assert_eq!(rx & 3, 2);
        let got = if generator { rx >> 28 } else { (rx >> 20) & 15 };
        assert_eq!(got, u32::from(n) + 1);
        assert!(plan.coupling.is_none());
    }
}
