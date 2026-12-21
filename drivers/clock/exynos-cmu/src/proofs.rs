use crate::wire;
#[kani::proof]
fn pll_bounds() {
    let osc: u32 = kani::any();
    let word: u32 = kani::any();
    if let Some(rate) = wire::pll_rate(osc, word) {
        assert!(osc != 0);
        assert!(rate <= u64::from(osc) * 1023);
        if word >> 31 == 0 {
            assert_eq!(rate, u64::from(osc));
            assert_eq!(word & 16, 0);
        }
    }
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
