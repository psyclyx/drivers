//! Counter visibility, lookup rounding and output scaling.
use crate::{
    Decrease, Events, Point, Rule, Table, Unit,
    governor::{fraction, frequency},
};
use clock::Demand;
use perf::Event;
#[kani::proof]
fn counters() {
    let raw: [u64; 8] = kani::any();
    let l2 = if kani::any() {
        Some(Event::Raw(0x17))
    } else {
        None
    };
    let e = Events { l2, ..Events::AMU };
    let c = e.decode(raw);
    assert_eq!(c.cycles, raw[0]);
    assert_eq!(c.instructions, Some(raw[1]));
    assert_eq!(c.memory_stall, Some(raw[3]));
    assert_eq!(c.l2, l2.map(|_| raw[4]));
    assert!(c.stall.is_none());
    assert!(c.l3.is_none());
    let a = raw[0];
    let b = raw[1];
    assert_eq!(Decrease::Wrap.delta(a, b).wrapping_add(b), a);
    assert_eq!(Decrease::Restart.delta(a, b), if a < b { a } else { a - b });
}
#[kani::proof]
#[kani::unwind(6)]
fn floor() {
    let first: u32 = kani::any();
    let second: u32 = kani::any();
    kani::assume(first > 0 && second > first);
    let p = [
        Point {
            khz: first,
            target: 5,
        },
        Point {
            khz: second,
            target: 9,
        },
    ];
    let t = Table::new(Rule::FloorKhz, &p).unwrap();
    let x: u32 = kani::any();
    assert_eq!(
        t.lookup(x),
        if x < first {
            0
        } else if x < second {
            5
        } else {
            9
        }
    );
}
#[kani::proof]
#[kani::unwind(6)]
fn mhz() {
    let p = [
        Point {
            khz: 200_800,
            target: 5,
        },
        Point {
            khz: 501_990,
            target: 9,
        },
    ];
    let x: u32 = kani::any();
    let lower = Table::new(Rule::FloorMhz, &p).unwrap();
    let upper = Table::new(Rule::CeilingMhz, &p).unwrap();
    assert_eq!(
        lower.lookup(x),
        if x < 200_000 {
            0
        } else if x < 501_000 {
            5
        } else {
            9
        }
    );
    assert_eq!(
        upper.lookup(x),
        if x < 1000 {
            0
        } else if x < 201_000 {
            5
        } else {
            9
        }
    );
}
/// A 32-bit rate never needs the 128-bit division.
fn not_wide(_: u64, _: u64, _: u32) -> u32 {
    panic!("the product fits 64 bits")
}
#[kani::proof]
#[kani::solver(kissat)]
#[kani::stub(crate::governor::scaled_wide, not_wide)]
fn units() {
    let n: u32 = kani::any();
    assert_eq!(
        Unit::Kilohertz.demand(n),
        if n == 0 {
            Demand::Off
        } else {
            Demand::Rate(u64::from(n) * 1000)
        }
    );
    // `frequency(n, 1000) == n`: two multiples of 1000 less than 1000
    // apart. The equality itself takes the solver a minute.
    let khz = u64::from(frequency(u64::from(n), 1000));
    assert!((u64::from(n) * 1000).wrapping_sub(khz * 1000) < 1000);
    let a: u64 = kani::any();
    assert_eq!(fraction(a, 0), 0);
    assert_eq!(frequency(a, 0), 0);
}
#[kani::proof]
fn fractions() {
    let base = u64::from(kani::any::<u8>());
    let count = u64::from(kani::any::<u8>());
    kani::assume(base > 0 && count <= base);
    let ratio = u64::from(fraction(count, base));
    assert!(ratio <= 10_000);
    assert!(ratio * base <= 10_000 * count);
    assert!((ratio + 1) * base > 10_000 * count);
}
