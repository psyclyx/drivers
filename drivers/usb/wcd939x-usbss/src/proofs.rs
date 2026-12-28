//! Masks, mode decoding and break before make.
use crate::{
    Mode, Orientation,
    regs::{self as r, Reg},
    wire::{self, Step},
};

#[kani::proof]
fn steps_leave_other_bits_alone() {
    let step = wire::set(Reg::SwitchEnable, kani::any(), kani::any());
    let old: u8 = kani::any();
    let new = step.apply(old);
    assert_eq!((old ^ new) & !step.mask, 0);
    assert_eq!((new ^ step.value) & step.mask, 0);
}

#[kani::proof]
fn mode_uses_three_bits() {
    let cell: u8 = kani::any();
    assert_eq!(Mode::from_cell(cell), Mode::from_cell(cell & 7));
    assert_eq!(Mode::from_cell(cell).is_none(), matches!(cell & 7, 4 | 6));
}

/// Apply a route to arbitrary contents; the position may only move while
/// the switches named by `gate` are open.
fn route(steps: &[Step], gate: u8, moved: u8) -> (u8, u8) {
    let (mut enable, mut select): (u8, u8) = (kani::any(), kani::any());
    let (before_enable, before_select) = (enable, select);
    for s in steps {
        match s.reg {
            Reg::SwitchEnable => enable = s.apply(enable),
            Reg::SwitchSelect0 => {
                let new = s.apply(select);
                assert!(new == select || enable & gate == 0);
                select = new;
            }
            _ => {}
        }
    }
    assert_eq!((enable ^ before_enable) & !gate, 0);
    assert_eq!((select ^ before_select) & !moved, 0);
    (enable & gate, select & moved)
}

#[kani::proof]
#[kani::unwind(7)]
fn routes_open_before_they_move() {
    let position = if kani::any() {
        r::SEL_USB
    } else {
        r::SEL_CHARGER
    };
    assert_eq!(
        route(&wire::data_route(position), r::EN_DATA, r::SEL_DATA),
        (r::EN_DATA, position)
    );
    let o = if kani::any() {
        Orientation::Cc1
    } else {
        Orientation::Cc2
    };
    assert_eq!(
        route(&wire::aux_route(o), r::EN_AUX, r::SEL_AUX),
        (r::EN_AUX, o.select())
    );
}
