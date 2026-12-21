//! Bounded cooling invariants.
use crate::{
    ctrl::order,
    power::{Levels, dynamic, load},
};
use clock::OperatingPoint;
#[kani::proof]
fn vote_order() {
    let lower: bool = kani::any();
    let [a, b, c] = order(lower);
    assert!(b == 1 && a + c == 2 && a != c);
    assert!((a == 0) == lower);
}
#[kani::proof]
fn idle_percent() {
    let time = u64::from(kani::any::<u8>());
    let idle = u64::from(kani::any::<u8>());
    let percent = load(time, idle);
    assert!(percent <= 100);
    if idle >= time {
        assert!(percent == 0);
    }
}
#[kani::proof]
fn nominal_power() {
    // At one volt and one GHz the coefficient is the raw milliwatt
    // value. The full mixed-frequency grid is exhaustive in tests/power.
    let c = u32::from(kani::any::<u16>());
    let point = OperatingPoint {
        khz: 1_000_000,
        uv: 1_000_000,
    };
    assert!(dynamic(c, point).unwrap() == c);
}
#[kani::proof]
#[kani::unwind(5)]
fn points() {
    let p = |khz| OperatingPoint { khz, uv: 1_000_000 };
    let pts = [p(3_000_000), p(2_000_000), p(1_000_000)];
    let levels = Levels::new(&pts).unwrap();
    let f: u32 = kani::any();
    let i = levels.index(f);
    assert!(i <= levels.maximum());
    assert!(i == 0 || levels.point(i).unwrap().khz >= f);
    assert!(i == levels.maximum() || levels.point(i + 1).unwrap().khz < f);
}

#[kani::proof]
fn accelerator_votes() {
    use crate::gcip::Votes;
    let a = Votes {
        governor: kani::any(),
        user: kani::any(),
        ceiling: kani::any(),
        paused: kani::any(),
    };
    let effective = a.state();
    assert!(effective >= a.governor && effective >= a.user && effective >= a.ceiling);
    assert!(effective == a.governor || effective == a.user || effective == a.ceiling);
    assert_eq!(
        effective,
        Votes {
            paused: !a.paused,
            ..a
        }
        .state()
    );
}

#[kani::proof]
#[kani::unwind(6)]
fn accelerator_budget() {
    use crate::gcip::{Point, Table};
    let top = Point {
        khz: 1100000,
        mw: 1300,
    };
    let points = [
        top,
        top,
        Point {
            khz: 600000,
            mw: 320,
        },
        Point {
            khz: 200000,
            mw: 90,
        },
    ];
    let table = Table::new(&points).unwrap();
    let budget: u32 = kani::any();
    let state = table.power_state(budget);
    assert!(state <= table.maximum());
    assert!(state == 0 || table.point(state - 1).unwrap().mw > budget);
    assert!(state == table.maximum() || table.point(state).unwrap().mw <= budget);
    assert_ne!(state, 1);
}
