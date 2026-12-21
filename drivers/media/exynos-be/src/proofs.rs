//! Checked frame geometry, DMA and mixer arithmetic.
use super::*;
use blit::Address;

fn size() -> Size {
    let w = u32::from(kani::any::<u16>());
    let h = u32::from(kani::any::<u16>());
    kani::assume((16..=8192).contains(&w) && (16..=16382).contains(&h));
    kani::assume((w | h) & 1 == 0);
    Size::new(w, h).unwrap()
}

fn block() -> Block {
    if kani::any() {
        Block::Mcfp
    } else if kani::any() {
        Block::Yuvp
    } else {
        Block::Rgbp
    }
}

#[kani::proof]
fn register_dimensions() {
    let w: u32 = kani::any();
    let h: u32 = kani::any();
    let parsed = Size::new(w, h);
    assert_eq!(
        parsed.is_ok(),
        w >= 16 && w <= 8192 && h >= 16 && h <= 16382 && w % 2 == 0 && h % 2 == 0
    );
    if let Ok(s) = parsed {
        assert_eq!(s.dimensions(), [w, h]);
        assert_eq!(s.packed() >> 16, w);
        assert_eq!(s.packed() & 0xffff, h);
        assert_eq!(s.reversed(), s.packed().rotate_left(16));
    }
}

#[kani::proof]
fn packing_codes() {
    let code: u32 = kani::any();
    let packing = Packing::from_raw(code);
    assert_eq!(packing.is_some(), matches!(code,0|4..=6|8..=10));
    if let Some(p) = packing {
        assert_eq!(p as u32, code);
        assert_eq!(p.packed(), code % 4 == 0);
        assert_eq!(p.precision(), 8 + (code >> 2) * 2);
    }
    let order = rgbp::Order::from_raw(code);
    assert_eq!(order.is_some(), code < 4);
    if let Some(b) = order {
        assert_eq!(b as u32, code);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn plane_layout() {
    let s = size();
    let code: u8 = kani::any();
    let Some(p) = Packing::from_raw(u32::from(code)) else {
        return;
    };
    let pitch = p.pitch(s);
    let bits = if p.packed() { p.precision() } else { 16 };
    let row = (s.width() * bits + 7) / 8;
    assert!(pitch >= row && pitch < row + 16 && pitch % 16 == 0);
    assert!(pitch <= 16384);
    let l = p.layout(s).unwrap();
    assert_eq!(l.pitch[0], pitch);
    assert_eq!(l.pitch[1], pitch);
    assert_eq!(l.pitch[2], 0);
    assert_eq!(l.pitch[3], 0);
    assert_eq!(l.offsets[0], 0);
    assert_eq!(l.offsets[1], pitch * s.height());
    assert_eq!(l.total, 2 * l.offsets[1]);
    assert!(l.total <= 0x2000_0000);
}

#[kani::proof]
fn mixer_weight_rounding() {
    let s = size();
    let n = s.width() / 2;
    let nib = mcfp::Weights::Nibbles.plane(s);
    let full = mcfp::Weights::Bytes.plane(s);
    // linux: is-hw-api-mcfp-v10_1.c, previous weight RDMA.
    let correction = if n % 4 == 1 { 2 } else { 1 };
    assert_eq!(nib.width(), ((s.width() / 4 + correction) / 2) * 2);
    assert_eq!(full.width(), ((n + 1) / 2) * 2);
    assert_eq!(nib.pitch(), n.div_ceil(32) * 16);
    assert_eq!(full.pitch(), n.div_ceil(16) * 16);
    assert_eq!(nib.rows(), s.height() / 2);
    assert_eq!(full.rows(), s.height() / 2);
    assert!(nib.bytes() <= full.bytes());
}

#[kani::proof]
fn motion_grid() {
    let s = size();
    let x: u8 = kani::any();
    let y: u8 = kani::any();
    let plane = mcfp::Motion {
        at: Address::base(0),
        x,
        y,
    }
    .plane(s);
    assert_eq!(plane.is_ok(), x <= 2 && y <= 3);
    if let Ok(p) = plane {
        assert_eq!(p.pitch(), p.width());
        assert_eq!(p.width(), 4 * (((s.width() - 1) >> (5 + x)) + 1));
        assert_eq!(p.rows(), ((s.height() - 1) >> (4 + y)) + 1);
        assert!(p.bytes() <= 1 << 20);
    }
}

#[kani::proof]
fn side_map_limits() {
    let at = Address::base(0);
    let width: u16 = kani::any();
    let rows: u16 = kani::any();
    let users: u32 = kani::any();
    let segment = yuvp::Segmentation {
        at,
        width,
        rows,
        consumers: yuvp::Consumers(users),
    }
    .plane();
    let grid = yuvp::Distribution {
        at,
        columns: width,
        rows,
        dual: kani::any(),
    }
    .plane();
    let hist = yuvp::Histogram { at, rows }.plane();
    let height_ok = rows != 0 && rows < 16384;
    assert_eq!(
        segment.is_ok(),
        height_ok && width != 0 && (1..=7).contains(&users)
    );
    if let Ok(p) = segment {
        assert_eq!(p.pitch(), u32::from(width));
        assert!(p.bytes() < 1 << 30);
    }
    assert_eq!(hist.is_ok(), height_ok);
    if let Ok(p) = hist {
        assert_eq!(p.bytes(), u32::from(rows) << 10);
    }
    assert_eq!(
        grid.is_ok(),
        (1..512).contains(&width) && (1..512).contains(&rows)
    );
    if let Ok(p) = grid {
        assert_eq!(p.pitch(), u32::from(width) << 2);
        assert!(p.bytes() < 1 << 20);
    }
}

#[kani::proof]
fn centered_rounding() {
    let value = i32::from(kani::any::<i16>());
    let shift: u8 = kani::any();
    kani::assume(shift <= 2);
    let rounded = radial::round(value, shift);
    let unit = 1i32 << shift;
    let expected = (value.abs() + unit / 2) / unit;
    assert_eq!(rounded.abs(), expected);
    assert_eq!(rounded, -radial::round(-value, shift));
    assert!((rounded * unit - value).abs() <= unit / 2);
}

#[kani::proof]
fn mixer_history_contract() {
    let Some(read) = Packing::from_raw(kani::any()) else {
        return;
    };
    let Some(write) = Packing::from_raw(kani::any()) else {
        return;
    };
    let previous = Image::new(0, read);
    let update = Address::base(2);
    let weights = Address::base(3);
    let i: u8 = kani::any();
    kani::assume(i <= 4);
    let mode = match i {
        0 => mcfp::Mode::Bypass,
        1 => mcfp::Mode::Prepare,
        2 => mcfp::Mode::First { previous, update },
        _ => mcfp::Mode::Normal {
            previous,
            weights,
            update: (i == 3).then_some(update),
        },
    };
    let store: bool = kani::any();
    let motion: bool = kani::any();
    let f = mcfp::Frame {
        output: if store {
            Output::Both(Image::new(1, write))
        } else {
            Output::Live
        },
        motion: motion.then_some(mcfp::Motion {
            at: Address::base(4),
            x: 0,
            y: 0,
        }),
        mode,
        ..mcfp::Frame::new(Size::new(32, 32).unwrap(), Input::Live)
    };
    let storage_ok = store == (1..4).contains(&i) && (!store || write.packed());
    let history_ok = if i < 2 {
        !motion
    } else {
        read.packed() && (!store || read == write)
    };
    assert_eq!(f.history().is_ok(), storage_ok && history_ok);
}

#[kani::proof]
#[kani::unwind(10)]
fn tuning_cannot_reach_common_or_dma() {
    let b = block();
    let start: usize = kani::any();
    let words: usize = kani::any();
    if tuning::valid(b, start, words) {
        assert!(start >= 0x3000 && start <= 0xfffc && start % 4 == 0);
        assert!(words != 0);
        assert!(start + 4 * words <= 0x10000);
        if b == Block::Mcfp {
            assert!(start >= 0x5000 && start + 4 * words <= 0x6900);
        }
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn lookup_banks_and_widths() {
    let b = block();
    let ram = if kani::any() {
        Ram::Shading
    } else if kani::any() {
        Ram::Tone
    } else {
        Ram::Face
    };
    let bank = if kani::any() { Bank::A } else { Bank::B };
    let a: u32 = kani::any();
    let z: u32 = kani::any();
    let words = [a, z];
    let count: usize = kani::any();
    kani::assume(count <= 2);
    let l = Lookup {
        ram,
        bank,
        words: &words[..count],
    };
    let port = ram.port(bank).offset;
    let expected = match ram {
        Ram::Shading => {
            assert!(matches!(port, 0x358c | 0x3590));
            b == Block::Rgbp && count == 2 && (a | z) < 0x8000
        }
        Ram::Tone | Ram::Face => {
            assert!(matches!(port, 0x5fac | 0x5fb4 | 0x5fc0 | 0x5fc8));
            b == Block::Yuvp && count != 0
        }
    };
    assert_eq!(l.check(b).is_ok(), expected);
    assert!(!tuning::valid(b, port, 1) || ram.block() != b);
}

#[kani::proof]
fn event_masks() {
    let b = block();
    let l = if kani::any() {
        Layout::Samsung
    } else {
        Layout::Lwis
    };
    let raw = Masks {
        pipeline: kani::any(),
        auxiliary: kani::any(),
        command: kani::any(),
    };
    let event = l.decode(b, raw);
    assert_eq!(l.decode(b, event.observed), event);
    assert_eq!(l.fatal(b).intersection(l.enabled(b)), l.fatal(b));
    assert_eq!(event.faults, raw.intersection(l.fatal(b)));
    assert_eq!(event.started, raw.pipeline & 1 != 0);
    assert_eq!(event.ended, raw.pipeline & 2 != 0);
    if event.link_error {
        assert!(event.faults.pipeline != 0 || event.faults.auxiliary != 0);
    }
    let channels = u32::from(event.readers) << 1 | u32::from(event.writers) << 12;
    assert_eq!(
        channels,
        if b == Block::Mcfp {
            raw.auxiliary & 0x7ffe
        } else {
            0
        }
    );
}
