//! Kani harnesses for the pure codecs. Run with
//! `scripts/kani.sh -p intel-lpss`.

use hw::bits::Bits;

use crate::regs::{Caps, ClockParams, LPSS_PRIV_LTR_SCALE_1US, LPSS_PRIV_LTR_SCALE_32US};
use crate::wire::Function;
use crate::wire::clock::{Divider, rational_best_approximation};
use crate::wire::ltr::{PM_QOS_LATENCY_ANY, ltr_us, ltr_value};

/// The approximation stays within its limits, has a non-zero
/// denominator, and is exact when the fraction already fits. Inputs are
/// bounded (6-bit fractions, 4-bit limits) so the Euclidean loop unwinds
/// in a few steps; the proptest covers wide inputs against brute force.
#[kani::proof]
#[kani::unwind(12)]
fn rational_within_limits() {
    let (n, d): (u16, u16) = (kani::any(), kani::any());
    let (mn, md): (u8, u8) = (kani::any(), kani::any());
    kani::assume(n < 1 << 6 && d >= 1 && d < 1 << 6 && mn >= 1 && md >= 1 && mn < 16 && md < 16);
    let (bn, bd) = rational_best_approximation(n.into(), d.into(), mn.into(), md.into());
    assert!(bn <= u64::from(mn) && bd <= u64::from(md));
    assert!(bd >= 1);
    if n <= u16::from(mn) && d <= u16::from(md) {
        // An exact representation exists: the result equals the fraction.
        assert_eq!(bn * u64::from(d), u64::from(n) * bd);
    }
}

/// M and N round-trip through the register and the gate bits are kept.
#[kani::proof]
fn divider_fields() {
    let cur = ClockParams(kani::any());
    let (m, n): (u32, u32) = (kani::any(), kani::any());
    kani::assume(m < 1 << 15 && n < 1 << 15);
    let v = Divider { m, n }.apply(cur);
    assert_eq!(Divider::decode(v), Divider { m, n });
    assert_eq!(v.get(ClockParams::CLK_EN), cur.get(ClockParams::CLK_EN));
    assert_eq!(
        v.get(ClockParams::CLK_UPDATE),
        cur.get(ClockParams::CLK_UPDATE)
    );
}

/// The LTR value only touches REQ, SCALE and VALUE, reports a
/// requirement exactly when given one, and in one of the two scales.
#[kani::proof]
fn ltr_encoding() {
    let cur: u32 = kani::any();
    let us: Option<u32> = kani::any();
    let v = ltr_value(cur, us);
    assert_eq!(v & !0x8fff, cur & !0x8fff);
    match us {
        Some(x) if x < PM_QOS_LATENCY_ANY => {
            let scale = v & (0b11 << 10);
            assert!(scale == LPSS_PRIV_LTR_SCALE_1US || scale == LPSS_PRIV_LTR_SCALE_32US);
            let got = ltr_us(v).unwrap();
            assert!(got <= x);
            if x <= 0x3ff {
                assert_eq!(got, x);
            } else {
                assert!(x - got < 32 || got == 0x3ff << 5);
            }
        }
        _ => assert_eq!(v & (1 << 15), 0),
    }
}

/// Every type field decodes to a function or to nothing, and the three
/// known ones round-trip through `LPSS_PRIV_CAPS`.
#[kani::proof]
fn function_types() {
    let caps = Caps(kani::any());
    let t = caps.get(Caps::TYPE);
    match Function::from_type(t) {
        Some(Function::I2c) => assert_eq!(t, 0),
        Some(Function::Uart) => assert_eq!(t, 1),
        Some(Function::Spi) => assert_eq!(t, 2),
        None => assert!(t > 2),
    }
}
