//! Bit ownership, board write range and reference selection.
use crate::{
    Reference, Step, Write, regs as r,
    wire::{INIT, RELEASE, TUNING},
};

fn owned(step: Step, old: u32) {
    let new = step.apply(old);
    assert_eq!(new & !step.mask, old & !step.mask);
    assert_eq!(new & step.mask, step.value);
    assert!(step.reg.offset < r::SIZE && step.reg.offset % 4 == 0);
}

#[kani::proof]
fn steps_change_only_their_own_bits() {
    let old: u32 = kani::any();
    let i: usize = kani::any();
    if i < INIT.len() {
        owned(INIT[i], old);
    }
    if i < TUNING.len() {
        owned(TUNING[i], old);
    }
    if i < RELEASE.len() {
        owned(RELEASE[i], old);
    }
}

#[kani::proof]
fn board_writes_stay_in_the_window() {
    let offset: usize = kani::any();
    assert_eq!(
        Write::new(kani::any(), offset).valid(),
        offset <= 0x298 && offset % 4 == 0
    );
}

#[kani::proof]
fn only_two_reference_rates_exist() {
    let hz: u32 = kani::any();
    let old: u32 = kani::any();
    match Reference::from_hz(hz) {
        Ok(reference) => {
            assert!(hz == 19_200_000 || hz == 38_400_000);
            owned(reference.step(), old);
            let select = reference.step().apply(old) >> 4 & 7;
            assert_eq!(select == 4, hz == 19_200_000);
        }
        Err(_) => assert!(hz != 19_200_000 && hz != 38_400_000),
    }
}
