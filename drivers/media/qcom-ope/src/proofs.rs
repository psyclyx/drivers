//! OPE packing, address and scheduling invariants.
use crate::{Alignment, Layout, Location, Pack, Plane, Pp, Read, Unpack, Work, Write, regs};

#[kani::proof]
fn dma_aperture() {
    let i = kani::any::<u64>();
    let o = kani::any::<u64>();
    let a = kani::any::<u32>();
    let b = kani::any::<u32>();
    let layout = Layout::new(i, a as usize, o, b as usize);
    let ie = u128::from(i) + u128::from(a);
    let oe = u128::from(o) + u128::from(b);
    assert_eq!(
        layout.is_ok(),
        i % 64 == 0
            && o % 64 == 0
            && a != 0
            && b != 0
            && ie <= 1 << 32
            && oe <= 1 << 32
            && (ie <= u128::from(o) || oe <= u128::from(i))
    );
}
#[kani::proof]
fn opposite_size_fields() {
    let width = kani::any();
    let height = kani::any();
    let p = Plane::new(0, width, height, 0);
    assert_eq!(p.read_size(), p.write_size().rotate_left(16));
    assert_eq!(p.read_size() as u16, height);
    assert_eq!(p.write_size() as u16, width);
}
#[kani::proof]
fn output_group_and_horizontal_offset() {
    let width = kani::any::<u16>();
    let x = kani::any::<u16>();
    let mut w = Write::new(Plane::new(0, width, 1, 131_072), Pack::Mipi10);
    w.x_init = x;
    let end = w.end();
    assert_eq!(
        end.is_ok(),
        width > 0
            && width % 4 == 0
            && x % 4 == 0
            && (u32::from(x) + u32::from(width)) / 4 * 5 <= 131_072
    );
    if let Ok(n) = end {
        assert_eq!(n, (u32::from(x) + u32::from(width)) / 4 * 5);
    }
}
#[kani::proof]
fn read_end_fits() {
    let width = kani::any::<u16>();
    let height = kani::any::<u16>();
    let offset = kani::any::<u32>();
    let v = Read::new(Plane::new(offset, width, height, 4096), Unpack::Plain12);
    let end = u64::from(offset) + u64::from(height.saturating_sub(1)) * 4096 + u64::from(width) * 2;
    let out = v.end();
    assert_eq!(
        out.is_ok(),
        height != 0 && width != 0 && width <= 2048 && end < 1 << 32
    );
    if let Ok(n) = out {
        assert_eq!(u64::from(n), end);
    }
}

#[kani::proof]
fn all_format_codes() {
    let in_modes = [
        Unpack::Plain128,
        Unpack::Plain8,
        Unpack::Plain10,
        Unpack::Plain12,
        Unpack::Plain14,
        Unpack::Plain20,
        Unpack::Argb10,
        Unpack::Argb12,
        Unpack::Argb14,
        Unpack::Plain32,
        Unpack::Plain64,
        Unpack::Tp10,
        Unpack::Mipi8,
        Unpack::Mipi10,
        Unpack::Mipi12,
        Unpack::Mipi14,
        Unpack::Plain16,
        Unpack::Swap128,
        Unpack::Swap8,
    ];
    let out_modes = [
        Pack::Plain128,
        Pack::Plain8,
        Pack::Swap8,
        Pack::Plain8From10,
        Pack::Swap8From10,
        Pack::Plain10,
        Pack::Plain12,
        Pack::Plain14,
        Pack::Plain16,
        Pack::Plain32,
        Pack::Plain64,
        Pack::Tp10,
        Pack::Mipi10,
        Pack::Mipi12,
    ];
    let i = kani::any::<usize>();
    let j = kani::any::<usize>();
    kani::assume(i < in_modes.len() && j < out_modes.len());
    let a = if kani::any() {
        Alignment::Low
    } else {
        Alignment::High
    };
    assert_eq!(in_modes[i].word(a), i as u32 | ((a as u32) << 5));
    assert_eq!(out_modes[j].word(a), j as u32 | ((a as u32) << 4));
}
#[kani::proof]
fn stripe_positions_and_sampling() {
    let n = kani::any::<usize>();
    let i = kani::any::<usize>();
    let s = Location::at(i, n);
    assert_eq!(s.is_ok(), i < n && n <= 48);
    if let Ok(loc) = s {
        assert_eq!(loc == Location::Full, n == 1);
        assert_eq!(loc == Location::Left, n > 1 && i == 0);
        assert_eq!(loc == Location::Right, n > 1 && i + 1 == n);
    }
    let pattern = Work::sampling(n);
    assert_eq!(pattern.is_ok(), n > 0 && n <= 32);
    if let Ok((period, bits)) = pattern {
        assert_eq!(period as usize, n);
        assert_eq!(bits.count_ones(), 1);
        assert_eq!(bits.trailing_zeros() + 1, period);
    }
}
#[kani::proof]
fn pp_writes_exclude_dma_and_status() {
    let block = kani::any::<u8>();
    let byte = kani::any::<u16>();
    let reg = Pp::new(block, byte);
    let span = if block == 15 || block == 16 {
        1024
    } else {
        512
    };
    assert_eq!(
        reg.is_ok(),
        block < 32 && byte >= 8 && byte < span && byte % 4 == 0
    );
    if let Ok(p) = reg {
        let status = Pp::status(block).unwrap() + regs::PP_BANK.offset as u32;
        assert!(p.offset() > status);
        assert!(p.offset() < regs::RD_VERSION.offset as u32);
        assert_eq!(p.offset() % 4, 0);
        if let Some(next) = Pp::status(block + 1) {
            assert!(p.offset() + 4 <= regs::PP_BANK.offset as u32 + next - 4);
        }
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn security_precedes_enabling_readers() {
    let protected: bool = kani::any();
    let plain = Layout::new(0x1000, 128, 0x2000, 128).unwrap();
    let layout = if protected { plain.secure() } else { plain };
    let luma = Plane::new(0, 8, 4, 8);
    let chroma = Plane::new(64, 8, 2, 8);
    let stripe = crate::Stripe::semiplanar(crate::Chroma::Nv12, luma, chroma)
        .semiplanar_output(crate::Port::VideoY, crate::Chroma::Nv12, luma, chroma)
        .unwrap();
    let mut selected = None;
    let mut enabled = 0;
    stripe.registers(layout, Location::Full, None, |r, v| {
        if r.offset == regs::RD_SECURITY.offset {
            assert!(selected.is_none());
            selected = Some(v);
        }
        if r.offset == regs::RM_CORE.offset || r.offset == regs::RM_CORE.at(1, 0xa0).offset {
            assert_eq!(selected, Some(u32::from(protected)));
            enabled += v;
        }
        if r.offset == regs::RD_GO.offset {
            assert_eq!(enabled, 2);
        }
    });
    assert_eq!(enabled, 2);
}
