use crate::wire;

/// An enabled PLL divides `osc * m` by `p << s`, and has no rate when a
/// factor is missing. A bypassed one runs at the oscillator's rate. The
/// stand-in shows which two numbers are divided.
#[kani::proof]
#[kani::stub(u64::checked_div, both_numbers)]
fn pll_terms() {
    let osc: u32 = kani::any();
    let word: u32 = kani::any();
    let (m, p, s) = ((word >> 16) & 1023, (word >> 8) & 63, word & 7);
    let rate = wire::pll_rate(osc, word);
    if osc == 0 {
        assert_eq!(rate, None);
    } else if word >> 31 == 0 {
        assert_eq!(rate, (word & 16 == 0).then_some(u64::from(osc)));
    } else if m == 0 || p == 0 {
        assert_eq!(rate, None);
    } else {
        let product = u64::from(osc) * u64::from(m);
        assert_eq!(rate, both_numbers(product, u64::from(p << s)));
    }
}

fn both_numbers(n: u64, d: u64) -> Option<u64> {
    assert!(n < 1 << 48 && d < 1 << 16);
    (d != 0).then_some(d << 48 | n)
}

/// No PLL is faster than the oscillator times its multiplier, which has ten
/// bits. Of the division this needs only that it never makes a number larger.
#[kani::proof]
#[kani::stub(u64::checked_div, no_larger)]
fn pll_bounds() {
    let osc: u32 = kani::any();
    let word: u32 = kani::any();
    if let Some(rate) = wire::pll_rate(osc, word) {
        assert!(osc != 0);
        let multiplier = if word >> 31 == 0 {
            1
        } else {
            (word >> 16) & 1023
        };
        assert!(rate <= u64::from(osc) * u64::from(multiplier));
    }
}

fn no_larger(n: u64, d: u64) -> Option<u64> {
    let q: u64 = kani::any();
    kani::assume(q <= n);
    (d != 0).then_some(q)
}

#[kani::proof]
fn minimum_divider() {
    let parent = u64::from(kani::any::<u8>());
    let hz = u64::from(kani::any::<u8>());
    let max = u16::from(kani::any::<u8>());
    let Some(ratio) = wire::divider(parent, hz, max, true) else {
        assert!(hz == 0 || parent < hz || max == 0);
        return;
    };
    assert!(ratio >= 1 && ratio <= max);
    assert!(parent / u64::from(ratio) >= hz);
    if ratio < max {
        assert!(parent / (u64::from(ratio) + 1) < hz);
    }
}
#[kani::proof]
fn qch_flags() {
    let w: u32 = kani::any();
    let c = wire::Channel::decode(w);
    assert_eq!(
        u32::from(c.automatic) | (u32::from(c.requested) << 1) | (u32::from(c.ignore_force) << 2),
        w & 7
    );
}
