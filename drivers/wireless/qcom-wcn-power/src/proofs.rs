//! Voltage arithmetic, plan bounds and retry policy.
use crate::{Rail, Side, aop::Margins, rails};
use core::time::Duration;

#[kani::proof]
fn regulator_output_covers_the_request() {
    let m = Margins::LINUX;
    let input: u32 = kani::any();
    let drop = if kani::any() { m.wake } else { m.sleep };
    match m.output(input, drop) {
        Some(v) => {
            assert!(v != 0);
            // Rounded up by less than one step, then corrected.
            let want = u64::from(input) + u64::from(drop);
            let got = u64::from(v) + u64::from(m.headroom);
            assert!(got >= want && got < want + u64::from(m.step));
            assert_eq!((v + m.headroom - drop) % m.step, 0);
        }
        None => assert!(input <= 4 || input > u32::MAX - 40),
    }
}

#[kani::proof]
fn arbitrary_margins_never_overflow() {
    let m = Margins {
        step: u32::from(kani::any::<u8>()),
        headroom: kani::any(),
        wake: kani::any(),
        sleep: kani::any(),
    };
    let input = u32::from(kani::any::<u16>());
    let out = m.output(input, m.wake);
    assert!(out != Some(0));
    if m.step == 0 {
        assert!(out.is_none());
    }
}

#[kani::proof]
#[kani::unwind(19)]
fn an_accepted_plan_fits_the_record() {
    let rail = Rail {
        voltage: kani::any(),
        load_ua: kani::any(),
        settle: Duration::ZERO,
        relax: kani::any(),
    };
    let plan = [rail; 18];
    let n: usize = kani::any();
    kani::assume(n <= plan.len());
    let mut r = rails::Rails::new(Side::Wlan, &plan[..n]);
    if r.valid() {
        assert!(n <= rails::MAX);
        r.adopt();
        assert_eq!(r.held().count_ones() as usize, n);
        if let (true, Some((min, max))) = (n > 0, rail.voltage) {
            assert!(max != 0 && min <= max);
        }
    }
}
