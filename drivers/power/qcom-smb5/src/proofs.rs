use crate::{Aicl, Allowance, Phase, Port, Termination, wire};
#[kani::proof]
fn steps() {
    let ma = kani::any();
    if let Ok(raw) = wire::encode(ma, 0, 8000, 50) {
        assert_eq!(u16::from(raw) * 50, ma);
    }
    let mv = kani::any();
    if let Ok(raw) = Aicl::continuous(mv) {
        assert_eq!(Aicl::threshold(raw), Some(mv));
    }
    if let Ok(Allowance::Continuous(v)) = Allowance::for_pps(mv, kani::any()) {
        assert!(Aicl::continuous(v).is_ok());
    }
    let retained = crate::sdam::Detection {
        code: mv,
        status: kani::any(),
    };
    assert_eq!(u64::from(retained.microvolts()), u64::from(mv) * 1038);
}
/// The upper threshold never encodes below the lower one, and neither is out
/// of range. One proof for each sign they share, and one for different ones.
#[kani::proof]
fn termination_above_zero() {
    let t = any_termination();
    kani::assume(t.high_ma >= 0 && t.low_ma >= 0);
    termination(t);
}
#[kani::proof]
fn termination_below_zero() {
    let t = any_termination();
    kani::assume(t.high_ma < 0 && t.low_ma < 0);
    termination(t);
}
#[kani::proof]
fn termination_around_zero() {
    let t = any_termination();
    kani::assume((t.high_ma < 0) != (t.low_ma < 0));
    termination(t);
}
fn any_termination() -> Termination {
    Termination {
        high_ma: kani::any(),
        low_ma: kani::any(),
    }
}
fn termination(t: Termination) {
    if let Ok([a, b, c, d]) = t.bytes() {
        assert!(i16::from_be_bytes([a, b]) >= i16::from_be_bytes([c, d]));
        assert!(t.high_ma <= 10000 && t.low_ma >= -10000);
    }
}
#[kani::proof]
fn orientation() {
    let bits = kani::any();
    assert_eq!(Phase::decode(bits) as u8, bits & 7);
    let p = Port::decode(bits, kani::any(), kani::any(), kani::any());
    if Port::accessory_rp(bits).is_some() {
        assert_eq!(Port::decode(9, bits, 0, 0).partner, crate::Partner::Debug);
        assert!((bits & 0x7f).is_power_of_two());
    }
    if let Ok(v) = p.vconn_bits() {
        assert!(p.orientation.is_some());
        assert_eq!(bits & 0x99, 9);
        assert_ne!(v & 4 != 0, bits & 2 != 0);
    }
}
#[kani::proof]
fn pd_budget() {
    use crate::Input;
    let op: u32 = kani::any();
    let budget: u16 = kani::any();
    match crate::policy::limit(op, budget) {
        Input::Suspend => assert!(op.min(u32::from(budget)) < 50),
        Input::Current(ma) => {
            assert!(ma >= 50 && ma <= budget && u32::from(ma) <= op);
            assert_eq!(ma % 50, 0);
            assert!(op.min(u32::from(budget)) - u32::from(ma) < 50);
        }
        _ => unreachable!(),
    }
}
#[kani::proof]
fn exclusive_gate() {
    use crate::secondary::Gate;
    use charger::secondary::Role;
    let g = Gate {
        config: kani::any(),
        command: kani::any(),
    };
    assert_eq!(g.permits(Role::Battery), g.permits(Role::System));
    assert!(!(g.permits(Role::Battery) && g.permits(Role::Parallel)));
    if g.inhibited() {
        assert!(!g.permits(Role::Battery));
        assert!(!g.permits(Role::Parallel));
    }
    if g.permits(Role::Battery) {
        assert_eq!(g.command & 29, 1);
    }
    if g.permits(Role::Parallel) {
        assert_eq!(g.command & 29, 4);
    }
}
#[kani::proof]
fn aggregate() {
    use crate::secondary::qualify::enough;
    use charger::{
        Load, Point,
        secondary::{Feed, Grant, Role, Supply},
    };
    let feed = Feed {
        supply: Supply::Usb,
        point: Point {
            uv: 5_000_000,
            ua: u32::MAX,
        },
    };
    let total = Load {
        float_uv: kani::any(),
        input_ua: kani::any(),
        charge_ua: kani::any(),
    };
    let primary = Load {
        float_uv: kani::any(),
        input_ua: kani::any(),
        charge_ua: kani::any(),
    };
    let input = kani::any();
    let charge = kani::any();
    let voltage = kani::any();
    if let Some(g) = Grant::split(Role::Parallel, feed, total, primary) {
        assert_eq!(
            enough(g, charge, input, voltage),
            total.input_ua <= u32::from(input) * 1000
                && total.charge_ua <= u32::from(charge) * 1000
                && total.float_uv <= u32::from(voltage) * 1000
        );
    }
}
#[kani::proof]
fn adapter_steps() {
    use crate::qc::{Mode, adapter::next};
    let mode = if kani::any() {
        Mode::Fixed
    } else {
        Mode::Pulsed
    };
    let mv = kani::any();
    let target = kani::any();
    kani::assume(mode.accepts(mv) && mode.accepts(target) && mv != target);
    let (new, command) = next(mode, mv, target);
    assert!(mode.accepts(new));
    assert!(new.abs_diff(target) < mv.abs_diff(target));
    match mode {
        Mode::Pulsed => {
            assert_eq!(mv.abs_diff(new), 200);
            assert_eq!(command, if mv < new { 1 } else { 2 });
        }
        Mode::Fixed => {
            assert_eq!(new, target);
            assert_eq!(
                command,
                match new {
                    5000 => 8,
                    9000 => 16,
                    12000 => 32,
                    _ => unreachable!(),
                }
            );
        }
    }
}
#[kani::proof]
fn temperature_difference() {
    let a: i32 = kani::any();
    let b: i32 = kani::any();
    let delta: u32 = kani::any();
    assert_eq!(
        crate::connector::sensors::hotter(a, b, delta),
        a > b && i64::from(a) - i64::from(b) >= i64::from(delta)
    );
}
#[kani::proof]
fn thermal_safety() {
    use crate::regulation::{Band, Zone};
    let outer = Band {
        hot: kani::any(),
        cold: kani::any(),
    };
    let inner = Band {
        hot: kani::any(),
        cold: kani::any(),
    };
    if inner.inside(outer) {
        assert!(inner.valid() && outer.valid());
        assert!(outer.hot < inner.hot && outer.cold > inner.cold);
        let [a, b, c, d] = inner.bytes();
        assert_eq!(u16::from_be_bytes([a, b]), inner.hot);
        assert_eq!(u16::from_be_bytes([c, d]), inner.cold);
    }
    let bits: u8 = kani::any();
    if let Ok(zone) = Zone::decode(bits) {
        assert_eq!(bits & 15, 0);
        assert_ne!(bits & 48, 48);
        assert_eq!(zone == Zone::Normal, bits & 48 == 0);
    }
}
#[kani::proof]
fn recharge_percent() {
    let pct = kani::any();
    let threshold = crate::Recharge::Percent(pct);
    match threshold.code() {
        Ok(v) => {
            assert!(pct <= 100 && v <= 255);
            assert_eq!(crate::feedback::percent(v as u8), pct);
        }
        Err(_) => assert!(pct > 100),
    }
    assert!(crate::feedback::percent(kani::any()) <= 100);
}
