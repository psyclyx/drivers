use crate::{tree::Frequency, wire::mask};
#[kani::proof]
fn fields() {
    let sel: u8 = kani::any();
    let hid: u8 = kani::any();
    let v = Frequency::new(1, sel, hid, 0, 0).config();
    assert_eq!(v.is_ok(), sel < 8 && hid < 32);
    if let Ok(n) = v {
        assert_eq!((n >> 8) & 7, u32::from(sel));
        assert_eq!(n & 31, u32::from(hid));
    }
}
#[kani::proof]
fn counter_width() {
    let w: u8 = kani::any();
    let m = mask(w);
    assert_eq!(m.is_ok(), w > 0 && w <= 16);
    if let Ok(v) = m {
        assert_eq!(v.count_ones(), u32::from(w));
    }
}

#[kani::proof]
fn debug_count() {
    use crate::{meter::frequency, regs::debug::MEASURE_CNT};
    let short: u32 = kani::any();
    let full: u32 = kani::any();
    let div: u8 = kani::any();
    let result = frequency(short, full, div);
    assert_eq!(
        result.is_ok(),
        short <= MEASURE_CNT && full <= MEASURE_CNT && div != 0
    );
    if let Ok(hz) = result {
        assert_eq!(hz == 0, short == full);
    }
}
#[kani::proof]
fn debug_routes() {
    use crate::meter::{Path, Source};
    let id: u16 = kani::any();
    if let Ok(r) = Source::Gcc(id).route() {
        assert!(r.gcc < 1024 && r.divider == 1 && r.path == Path::Direct);
    }
    if let Ok(r) = Source::Display(id).route() {
        assert!(r.gcc == 0x41 && r.divider == 4 && matches!(r.path, Path::Display(_)));
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn table_floor() {
    let [a, b, c, max]: [u32; 4] = kani::any();
    kani::assume(0 < a && a < b && b < c);
    let rates = [a, b, c].map(|hz| Frequency {
        hz,
        ..Frequency::XO
    });
    let result = crate::wire::floor(&rates, max);
    assert_eq!(result.is_ok(), max >= a);
    if let Ok(hz) = result {
        assert!(hz <= max);
        assert!(hz == a || hz == b || hz == c);
        assert!(hz >= b || max < b);
        assert!(hz >= c || max < c);
    }
}
/// Any core rate the graphics table spans is half of a PLL0 rate inside
/// the VCO range, and whatever corner the core needs on MX covers the PLL.
#[kani::proof]
#[kani::unwind(9)]
fn graphics_rate() {
    use crate::gpucc;
    let hz: u32 = kani::any();
    kani::assume((124_800_000..=875_000_000).contains(&hz));
    let f = Frequency::new(hz, 1, 3, 0, 0);
    let doubled = f.parent_rate().unwrap();
    assert_eq!(doubled, 2 * hz);
    assert!((249_600_000..=2_000_000_000).contains(&doubled));
    let core = gpucc::VDD_GFX3D_MX.select(hz).unwrap();
    assert!(core >= gpucc::VDD_PLL.select(doubled).unwrap());
    assert_eq!(gpucc::VDD_GFX3D_GX.select(hz), Some(core));
}

/// Fractions of a DisplayPort clock always program: the counters fit their
/// width for every ratio up to one.
#[kani::proof]
fn stream_counters() {
    use crate::tree::{Mode, Root};
    let (m, n): (u16, u16) = kani::any();
    kani::assume(0 < m && m < n);
    let root = Root {
        slot: 0,
        cmd: 0,
        mnd: 16,
        safe: false,
        dfs: false,
        propagate: true,
        mux: &[],
        mode: Mode::Dp,
        rates: &[],
    };
    let f = Frequency::new(1, 1, 1, m, n);
    let c = root.counters(f, 1, 2).unwrap().unwrap();
    assert!(c.m <= 0xffff && c.n <= 0xffff && c.d <= 0xffff);
    assert_eq!((!c.n & 0xffff) + c.m, u32::from(n));
}
/// Every fraction found fits the counter.
#[kani::proof]
#[kani::unwind(8)]
fn ratio_bounds() {
    let (num, den, max): (u8, u8, u8) = kani::any();
    kani::assume(0 < num && num < 8 && 0 < den && den < 8 && 0 < max && max < 8);
    if let Some((n, d)) = crate::wire::ratio(num.into(), den.into(), max.into()) {
        assert!(0 < n && n <= u16::from(max) && 0 < d && d <= u16::from(max));
    }
}
