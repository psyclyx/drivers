//! Selector invariants for full-width inputs and common output formats.
use crate::{LinearRange, ramp_time};

#[kani::proof]
fn decoded_voltage_is_exact() {
    let sel: u16 = kani::any();
    let r = LinearRange::new(kani::any(), kani::any(), kani::any(), kani::any());
    let result = r.list(sel);
    if sel >= r.min_sel && sel <= r.max_sel {
        let full = u64::from(r.min_uv) + u64::from(sel - r.min_sel) * u64::from(r.step_uv);
        assert_eq!(result, u32::try_from(full).ok());
    } else {
        assert!(result.is_none());
    }
}

#[kani::proof]
fn smallest_encodable_voltage() {
    let lo: u32 = kani::any();
    let hi: u32 = kani::any();
    let r = LinearRange::new(400_000, 7, 255, 6250);
    if let Some(setting) = r.map(lo, hi) {
        assert!(setting.uv >= lo && setting.uv <= hi);
        assert_eq!(r.list(setting.selector), Some(setting.uv));
        assert!(setting.selector == r.min_sel || r.list(setting.selector - 1).unwrap() < lo);
    } else {
        let sel = u16::from(kani::any::<u8>());
        if let Some(v) = r.list(sel) {
            assert!(v < lo || v > hi);
        }
    }
}

#[kani::proof]
fn fixed_voltage() {
    let v: u32 = kani::any();
    let sel: u16 = kani::any();
    let r = LinearRange::new(v, sel, sel, 0);
    let lo: u32 = kani::any();
    let hi: u32 = kani::any();
    assert_eq!(r.map(lo, hi).is_some(), lo <= v && v <= hi);
    assert_eq!(r.exact(v), Some(sel));
}

#[kani::proof]
fn restrictions_preserve_selectors() {
    let r = LinearRange::new(400_000, 0, 255, 5000);
    let lo: u16 = kani::any();
    let hi: u16 = kani::any();
    if let Some(narrow) = r.restricted(lo, hi) {
        let sel: u16 = kani::any();
        if sel < lo || sel > hi {
            assert!(narrow.list(sel).is_none());
        } else {
            assert_eq!(narrow.list(sel), r.list(sel));
        }
    }
}

/// Enough whole µs to cross the span at any slew rate, and none to spare.
/// The µs are read from where [`in_nanos`] puts them.
#[kani::proof]
#[kani::stub(u32::div_ceil, div_ceil)]
#[kani::stub(hw::time::us, in_nanos)]
fn ramp_rounds_up_for_either_direction() {
    let (from, to, rate): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    let Some(dt) = ramp_time(from, to, rate) else {
        assert_eq!(rate, 0);
        return;
    };
    let span = u64::from(from.abs_diff(to));
    let crossed = u64::from(dt.subsec_nanos()) + dt.as_secs() * 1_000_000_000;
    let crossed = crossed * u64::from(rate);
    assert!(crossed >= span && crossed - span < u64::from(rate));
}

fn in_nanos(n: u64) -> core::time::Duration {
    core::time::Duration::from_nanos(n)
}

/// The result counts µs. At 10 µV/ns even the full `u32` span is less than
/// half a second of them.
#[kani::proof]
fn ramp_is_in_microseconds() {
    let us: u32 = kani::any();
    kani::assume(us <= u32::MAX.div_ceil(10_000));
    let dt = ramp_time(0, us, 1).unwrap();
    assert_eq!((dt.as_secs(), dt.subsec_nanos()), (0, us * 1000));
}

#[kani::proof]
#[kani::unwind(5)]
fn shared_minimum() {
    let levels: [u16; 3] = kani::any();
    let index = usize::from(kani::any::<u8>() % 3);
    let level: u16 = kani::any();
    let selected = crate::shared::demand(&levels, index, level);
    let mut expected = levels;
    expected[index] = level;
    assert_eq!(selected, expected[0].max(expected[1]).max(expected[2]));
}

#[kani::proof]
fn sequence_step() {
    let n = usize::from(kani::any::<u8>());
    let held = usize::from(kani::any::<u8>());
    let target = usize::from(kani::any::<u8>());
    let pending = kani::any();
    match crate::sequence::next(n, held, pending, target) {
        Err(_) => assert!(held > n || target > n || pending && target >= held),
        Ok(None) => assert!(held <= n && held == target && !pending),
        Ok(Some((index, on))) => {
            assert!(index < n);
            assert_eq!(on, held < target);
            assert!(!pending || !on);
            let active = index + usize::from(on);
            assert_eq!(active.abs_diff(target) + 1, held.abs_diff(target));
            assert_eq!(active.abs_diff(held), 1);
            assert_eq!(index + 1, active.max(held));
        }
    }
}

#[kani::proof]
fn relax() {
    use crate::demand::Demand;
    let request = Demand {
        enabled: kani::any(),
        voltage: kani::any(),
        load_ua: kani::any(),
    };
    let low = request.relaxed();
    assert_eq!(low.enabled, request.enabled);
    assert_eq!(low.load_ua, request.load_ua.map(|_| 0));
    assert_eq!(low.voltage, request.voltage.map(|(_, hi)| (0, hi)));
    assert!(!request.valid() || low.valid());
    assert_eq!(low.relaxed(), low);
}

#[kani::proof]
fn combine_physical_demands() {
    use crate::demand::Demand;
    let request = || Demand {
        enabled: kani::any(),
        voltage: kani::any(),
        load_ua: kani::any(),
    };
    let (a, b) = (request(), request());
    let next = a.merge(b);
    assert_eq!(next, b.merge(a));
    let sum = u64::from(a.load_ua.unwrap_or(0)) + u64::from(b.load_ua.unwrap_or(0));
    let (l, h) = a.voltage.unwrap_or((0, u32::MAX));
    let (x, y) = b.voltage.unwrap_or((0, u32::MAX));
    assert_eq!(
        next.is_some(),
        a.valid() && b.valid() && l.max(x) <= h.min(y) && u32::try_from(sum).is_ok()
    );
    if let Some(v) = next {
        assert_eq!(v.enabled, a.enabled || b.enabled);
        assert_eq!(
            v.load_ua.is_some(),
            a.load_ua.is_some() || b.load_ua.is_some()
        );
        assert_eq!(u64::from(v.load_ua.unwrap_or(0)), sum);
        assert_eq!(
            v.voltage.is_some(),
            a.voltage.is_some() || b.voltage.is_some()
        );
        assert_eq!(v.voltage.unwrap_or((0, u32::MAX)), (l.max(x), h.min(y)));
    }
}

#[kani::proof]
fn unconfirmed_intervals_keep_the_longest() {
    let mut pending = crate::Settle::new();
    let a = hw::time::us(u64::from(kani::any::<u32>()));
    let b = hw::time::us(u64::from(kani::any::<u32>()));
    pending.arm(a);
    pending.arm(b);
    assert_eq!(pending.pending(), !a.is_zero() || !b.is_zero());
    assert!(pending.unconfirmed >= a && pending.unconfirmed >= b);
    assert!(pending.unconfirmed == a || pending.unconfirmed == b);
}

/// `u32::div_ceil` by its definition, as [`hw::stubs::div_ceil`] is for
/// `u64`: the one `q` whose multiple of `d` lies in `n..n + d`.
fn div_ceil(n: u32, d: u32) -> u32 {
    assert!(d != 0);
    let (n, d) = (u64::from(n), u64::from(d));
    let q: u32 = kani::any();
    let multiple = u64::from(q) * d;
    kani::assume(multiple >= n && multiple - n < d);
    q
}
