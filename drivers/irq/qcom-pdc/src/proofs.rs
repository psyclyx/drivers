use crate::{
    Config, Range,
    regs::{IRQ_CFG, IRQ_ENABLE_BANK, PDC_VERSION},
    wire::find,
};
/// Any range gives an interrupt inside of it, or none.
#[kani::proof]
#[kani::unwind(3)]
fn any_range() {
    let one = || Range {
        pin: kani::any(),
        spi: kani::any(),
        count: kani::any(),
    };
    let ranges = [one(), one()];
    let index = kani::any();
    if let Some(p) = find(&ranges, index) {
        assert!(p.index() == index && p.intid() >= 32);
        assert!(ranges.iter().any(|r| {
            let first = u32::from(r.spi) + 32;
            index >= r.pin && p.intid() == first + u32::from(index - r.pin)
        }));
    }
}
/// The registers of a pin stay in their arrays and in the windows, and no
/// two pins of SM8850 share an interrupt.
#[kani::proof]
#[kani::unwind(26)]
fn sm8850() {
    let cfg = Config::SM8850;
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    if let (Some(a), Some(b)) = (cfg.pin(a), cfg.pin(b)) {
        assert!(a == b || a.intid() != b.intid());
        let (word, bit) = a.spi_bit();
        assert!(4 * word + 4 <= cfg.spi_size);
        assert_eq!(32 * (word as u32 + 1) + bit.trailing_zeros(), a.intid());
        let (word, _) = a.enable_bit();
        assert!(IRQ_ENABLE_BANK.at(word, 4).offset < IRQ_CFG.offset);
        assert!(IRQ_CFG.at(usize::from(a.index()), 4).offset < PDC_VERSION.offset);
    }
}
