//! Transfer units and clock ratios against the vendor arithmetic.
#![allow(clippy::unreadable_literal)]
use proptest::prelude::*;
use qcom_dp::{Blend, Lanes, Link, Rate, Unit, unit::clock_ratio};

/// Active, blanking, kHz, link MHz, lanes, bits per pixel, error
/// correction, then DP_TU, DP_VALID_BOUNDARY, DP_VALID_BOUNDARY_2, M and N.
/// Printed by dp_panel_tu.c and rational.c compiled for the host.
type Row = (u16, u16, u32, u32, u8, u8, u8, [u32; 5]);
#[rustfmt::skip]
const VENDOR: &[Row] = &[
    (640, 160, 25175, 162, 1, 18, 0, [0x30, 0x410012, 0x610023, 0x2756, 0xfd20]),
    (640, 160, 25175, 270, 1, 30, 1, [0x21, 0x4b000d, 0x920019, 0xd2a, 0x8d2f]),
    (640, 160, 25175, 540, 2, 30, 0, [0x3c, 0xa40006, 0x21000b, 0xbea, 0xff8e]),
    (640, 160, 25175, 810, 4, 24, 1, [0x3d, 0x1f60002, 0xed0003, 0x456, 0x8b82]),
    (800, 256, 40000, 270, 1, 24, 0, [0x23, 0x2f0010, 0, 0x12f6, 0x8000]),
    (800, 256, 40000, 540, 2, 18, 1, [0x3d, 0xa30006, 0xc5000b, 0x97b, 0x8000]),
    (800, 256, 40000, 810, 4, 18, 0, [0x23, 0x740001, 0, 0x652, 0x8000]),
    (1024, 320, 65000, 270, 1, 24, 1, [0x31, 0x230025, 0, 0x1ed0, 0x8000]),
    (1024, 320, 65000, 540, 2, 24, 0, [0x2c, 0x500009, 0x710011, 0xf68, 0x8000]),
    (1024, 320, 65000, 810, 4, 18, 1, [0x3c, 0xb50003, 0x3e0005, 0xa45, 0x8000]),
    (1280, 370, 74250, 270, 2, 24, 0, [0x3e, 0x38001a, 0, 0x2333, 0x8000]),
    (1280, 370, 74250, 540, 4, 18, 1, [0x23, 0x5c0003, 0x160005, 0x1199, 0x8000]),
    (1366, 426, 85500, 162, 2, 18, 0, [0x1f, 0x150013, 0, 0x438e, 0x8000]),
    (1366, 426, 85500, 270, 4, 24, 0, [0x20, 0x370008, 0x2b000f, 0x2888, 0x8000]),
    (1366, 426, 85500, 810, 1, 18, 1, [0x2f, 0x66000c, 0x7f0017, 0xd82, 0x8000]),
    (1600, 200, 108000, 162, 4, 24, 1, [0x23, 0x230013, 0x760025, 0x5555, 0x8000]),
    (1600, 200, 108000, 540, 2, 18, 0, [0x27, 0x330009, 0, 0x1999, 0x8000]),
    (1600, 200, 108000, 810, 2, 30, 1, [0x25, 0x51000a, 0x5e0013, 0x1111, 0x8000]),
    (1920, 280, 148500, 540, 1, 18, 0, [0x26, 0x260019, 0xd20031, 0x2333, 0x8000]),
    (1920, 280, 148500, 810, 2, 18, 1, [0x28, 0x420009, 0x120011, 0x1777, 0x8000]),
    (1920, 160, 138500, 270, 2, 30, 0, [0x24, 0x100024, 0x7a0047, 0x41a8, 0x8000]),
    (1920, 160, 138500, 540, 4, 24, 1, [0x28, 0x390009, 0xb10011, 0x20d4, 0x8000]),
    (1920, 80, 133320, 162, 4, 18, 0, [0x35, 0x240019, 0, 0x6956, 0x8000]),
    (1920, 80, 133320, 540, 1, 30, 1, [0x26, 0x160025, 0, 0x2b66, 0xafc8]),
    (1920, 80, 133320, 810, 2, 30, 0, [0x36, 0x580011, 0, 0x29cc, 0xfdf1]),
    (1920, 280, 297000, 810, 1, 18, 1, [0x2d, 0x160027, 0x18004d, 0x2eee, 0x8000]),
    (2560, 160, 241500, 540, 2, 24, 0, [0x34, 0x200024, 0x450047, 0x393e, 0x8000]),
    (2560, 160, 241500, 810, 4, 24, 1, [0x2f, 0x37000b, 0, 0x2629, 0x8000]),
    (3440, 160, 319750, 270, 4, 24, 0, [0x20, 0xf001e, 0xf7003b, 0x9795, 0x8000]),
    (3440, 160, 319750, 810, 4, 24, 1, [0x3e, 0x3b0014, 0x810027, 0x3287, 0x8000]),
    (3840, 560, 297000, 810, 2, 30, 0, [0x1f, 0x150016, 0, 0x2eee, 0x8000]),
    (3840, 160, 533250, 540, 4, 24, 1, [0x35, 0x140029, 0, 0x7e66, 0x8000]),
    (3840, 80, 522614, 810, 4, 18, 1, [0x2a, 0x270010, 0, 0x62b6, 0x98fe]),
    (5120, 160, 483250, 540, 4, 30, 0, [0x27, 0x120022, 0x790043, 0x728c, 0x8000]),
    (1921, 161, 138571, 270, 2, 24, 1, [0x28, 0x190021, 0x530041, 0x7ecc, 0xf70f]),
    (1921, 161, 138571, 540, 4, 24, 0, [0x1f, 0x3a0007, 0x51000d, 0x3f66, 0xf70f]),
];
fn link(mhz: u32, lanes: u8, fec: bool) -> Link {
    let rate = Rate::parse((mhz / 27) as u8).unwrap();
    Link {
        fec,
        ..Link::new(rate, Lanes::parse(lanes).unwrap())
    }
}
#[test]
fn vendor_values() {
    for &(active, blank, khz, mhz, lanes, bits, fec, expected) in VENDOR {
        let link = link(mhz, lanes, fec != 0);
        let unit = Unit::calculate(link, khz, active, blank, bits).unwrap();
        let [size, valid, blend] = unit.registers();
        let (m, n) = clock_ratio(link.rate.symbol_khz(), khz).unwrap();
        assert_eq!(
            [size, valid, blend, m, n],
            expected,
            "{active}+{blank} at {khz}, {link:?}"
        );
    }
}
/// The full sweep of 827 rows, compared by FNV hash of all values.
#[test]
fn vendor_sweep() {
    const MODES: [(u16, u16, u32); 20] = [
        (640, 160, 25_175),
        (800, 256, 40_000),
        (1024, 320, 65_000),
        (1280, 370, 74_250),
        (1366, 426, 85_500),
        (1600, 200, 108_000),
        (1920, 280, 148_500),
        (1920, 160, 138_500),
        (1920, 80, 133_320),
        (1920, 280, 297_000),
        (2560, 160, 241_500),
        (2560, 80, 469_000),
        (3440, 160, 319_750),
        (3840, 560, 297_000),
        (3840, 560, 594_000),
        (3840, 160, 533_250),
        (3840, 80, 522_614),
        (4096, 304, 556_744),
        (5120, 160, 483_250),
        (1921, 161, 138_571),
    ];
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut rows = 0;
    for (active, blank, khz) in MODES {
        for mhz in [162, 270, 540, 810] {
            for lanes in [1, 2, 4] {
                for (bits, fec) in [
                    (18, false),
                    (18, true),
                    (24, false),
                    (24, true),
                    (30, false),
                    (30, true),
                ] {
                    let link = link(mhz, lanes, fec);
                    if khz * u32::from(bits) > link.payload_kbps() {
                        continue;
                    }
                    let unit = Unit::calculate(link, khz, active, blank, bits).unwrap();
                    let [size, valid, blend] = unit.registers();
                    let (m, n) = clock_ratio(mhz * 1000, khz).unwrap();
                    for v in [size, valid, blend, m, n] {
                        hash = (hash ^ u64::from(v)).wrapping_mul(0x100_0000_01b3);
                    }
                    rows += 1;
                }
            }
        }
    }
    assert_eq!((rows, hash), (827, 0x98fb_b9b8_0f62_88de));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(32))]
    /// Units stay within the register fields and carry at least the pixel
    /// rate, and never more than one symbol per unit too many.
    #[test]
    fn units_carry_the_stream(
        khz in 20_000u32..=675_000,
        active in 320u16..=7680,
        blank in 40u16..=1024,
        code in prop::sample::select(vec![6u8, 10, 20, 30]),
        lanes in prop::sample::select(vec![1u8, 2, 4]),
        bits in prop::sample::select(vec![18u8, 24, 30]),
        fec: bool,
    ) {
        let link = Link { fec, ..Link::new(Rate::parse(code).unwrap(), Lanes::parse(lanes).unwrap()) };
        prop_assume!(link.fits(khz, bits));
        let unit = Unit::calculate(link, khz, active, blank, bits).unwrap();
        prop_assert!((32..=64).contains(&unit.size) && (1..=unit.size).contains(&unit.valid));
        let share = f64::from(khz) * f64::from(bits) / f64::from(link.payload_kbps());
        let average = match unit.blend {
            None => f64::from(unit.valid),
            Some(Blend { upper, lower }) => {
                prop_assert!((1..=15).contains(&upper) && (1..=15).contains(&lower));
                f64::from(unit.valid) - f64::from(lower) / f64::from(upper + lower)
            }
        };
        let need = share * f64::from(unit.size);
        prop_assert!(average > need * 0.999 && average < need * 1.002 + 1.0, "{average} {need}");
        let (m, n) = clock_ratio(link.rate.symbol_khz(), khz).unwrap();
        prop_assert!(m < 1 << 24 && (0x8000..1 << 16).contains(&n));
        let ratio = f64::from(khz) / f64::from(link.rate.symbol_khz());
        prop_assert!((f64::from(m) / f64::from(n) / ratio - 1.0).abs() < 1e-3);
    }
}
