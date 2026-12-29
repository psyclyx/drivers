//! Trigger dimensions, programming addresses and selector bounds.
use crate::{
    Limits, Program,
    regs::{
        CONDITION_DECODE_STEP, CONDITION_SELECT_STEP, GROUPS, STRIDE, TIMER0_COMPARE_STEP, WORDS,
    },
};
fn limits() -> Limits {
    Limits {
        steps: kani::any(),
        conditions: kani::any(),
        registers: kani::any(),
        comparisons: kani::any(),
        lines: kani::any(),
    }
}
#[kani::proof]
fn shape() {
    let l = limits();
    let want = (1..=8).contains(&l.steps)
        && (1..=4).contains(&l.conditions)
        && (1..=24).contains(&l.registers)
        && l.comparisons <= 8
        && l.lines <= 4;
    assert_eq!(l.valid(), want);
}
#[kani::proof]
fn addresses() {
    let step = usize::from(kani::any::<u8>() & 7);
    let group = usize::from(kani::any::<u8>() & 3);
    let index = usize::from(kani::any::<u8>());
    kani::assume(index < WORDS);
    let r = GROUPS[group].at(step, STRIDE).at(index, 4).offset;
    assert_eq!(r, 0x74 + step * 0x1d8 + group * 0x60 + index * 4);
    assert!(r < 0xf00);
    assert!(r < TIMER0_COMPARE_STEP.at(step + 1, STRIDE).offset);
    assert!(
        CONDITION_DECODE_STEP.at(step, STRIDE).at(3, 4).offset
            < CONDITION_SELECT_STEP.at(step, STRIDE).offset
    );
}
#[kani::proof]
fn selectors() {
    let l = limits();
    kani::assume(l.valid());
    let mut p = Program::new(l).unwrap();
    let s: u8 = kani::any();
    let g: u8 = kani::any();
    let i: u8 = kani::any();
    assert_eq!(
        p.group(s, g, i, 1).is_ok(),
        s < l.steps && g < 4 && i < l.registers
    );
    assert_eq!(
        p.condition(s, i, 0, 1).is_ok(),
        s < l.steps && i < l.conditions
    );
    assert_eq!(p.compare(s, 0, 0).is_ok(), s < l.comparisons);
}
