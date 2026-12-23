//! CAL type, protocol tag and voltage unit invariants.
use crate::{
    Margin,
    ctrl::{PREFIX, index},
};
#[kani::proof]
fn type_and_slot() {
    let n: u8 = kani::any();
    assert_eq!(index(PREFIX | u32::from(n)), Ok(n));
}
#[kani::proof]
fn voltage_units() {
    let offset: i32 = kani::any();
    assert_eq!(
        Margin::Microvolts(offset).encode().is_ok(),
        offset.unsigned_abs() > 100
    );
    let percent: i8 = kani::any();
    assert_eq!(
        Margin::Percent(percent).encode().is_ok(),
        percent.unsigned_abs() <= 100
    );
}

/// A minimum in Hz becomes whole kHz, rounded up, or is refused when that
/// is zero or too large for the firmware.
#[kani::proof]
#[kani::stub(u64::div_ceil, div_ceil)]
fn minimum_khz() {
    let hz: u64 = kani::any();
    match crate::clocks::minimum(clock::Demand::Rate(hz)) {
        Ok(khz) => {
            let ceiling = u64::from(khz) * 1000;
            assert!(hz > 0 && ceiling >= hz && ceiling - hz < 1000);
        }
        Err(_) => assert!(hz == 0 || hz > u64::from(u32::MAX) * 1000),
    }
}

/// `u64::div_ceil` by its definition for every `n`, where `hw::stubs` stops
/// short of the largest: `q * d` can then exceed 64 bits.
fn div_ceil(n: u64, d: u64) -> u64 {
    assert!(d != 0);
    let q: u64 = kani::any();
    let multiple = u128::from(q) * u128::from(d);
    kani::assume(multiple >= u128::from(n) && multiple - u128::from(n) < u128::from(d));
    q
}

#[kani::proof]
fn maximum_khz() {
    let hz: u64 = kani::any();
    match crate::clocks::maximum(clock::Ceiling::Rate(hz)) {
        Ok(khz) => {
            let effective = u64::from(khz) * 1000;
            assert!(effective <= hz && khz > 0);
            assert!(khz == u32::MAX || effective + 1000 > hz);
        }
        Err(_) => assert!(hz < 1000),
    }
}

#[kani::proof]
fn cooling_index() {
    let count: u8 = kani::any();
    kani::assume(count != 0);
    let offset: u8 = kani::any();
    let raw: u32 = kani::any();
    let slot = crate::opp::index(raw, offset, count);
    assert!(slot < count);
    if raw <= u32::from(offset) {
        assert_eq!(slot, 0);
    } else if raw - u32::from(offset) < u32::from(count) {
        assert_eq!(raw, u32::from(offset) + u32::from(slot));
    } else {
        assert_eq!(slot, count - 1);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn dependency_order() {
    use crate::constraints::{Graph, Link, Row};
    let rows = [Row {
        khz: 10,
        constraint_khz: 7,
    }];
    let a = usize::from(kani::any::<bool>());
    let b = 1 - a;
    let links = [Link {
        source: a,
        supply: b,
        rows: &rows,
    }];
    let graph = Graph::<2>::new(&links).unwrap();
    assert_eq!(graph.order()[0], a);
    assert_eq!(graph.order()[1], b);
    let cycle = [
        links[0],
        Link {
            source: b,
            supply: a,
            rows: &rows,
        },
    ];
    assert!(Graph::<2>::new(&cycle).is_err());
}
#[kani::proof]
#[kani::unwind(4)]
fn rounded_minimum() {
    use crate::constraints::{Link, Row};
    let rows = [
        Row {
            khz: 20,
            constraint_khz: 7,
        },
        Row {
            khz: 10,
            constraint_khz: 4,
        },
    ];
    let link = Link {
        source: 0,
        supply: 1,
        rows: &rows,
    };
    let khz: u32 = kani::any();
    assert_eq!(link.required(khz), if khz > 10 { 7 } else { 4 });
}
