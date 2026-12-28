//! Wake, resource and event invariants.
use crate::{Chip, Config, Controller, Event, Rail, Supply, Timeouts, Touch, Wake};
use gpio::Line;
use hw::Instant;
#[kani::proof]
fn wake_expiration() {
    let now = Instant::from_nanos(kani::any());
    let a = Instant::from_nanos(kani::any());
    let b = Instant::from_nanos(kani::any());
    let permanent = kani::any();
    let hold = Wake {
        command: Some(a),
        interrupt: Some(b),
        permanent,
    };
    assert_eq!(hold.held(now), permanent || a > now || b > now);
    if let Some(d) = hold.deadline(now) {
        assert!(d > now && d >= a && d >= b);
    }
}
/// A record never leaves its area and keeps the detail's length.
#[kani::proof]
#[kani::unwind(3)]
fn record_detail() {
    let data: [u8; crate::DETAIL + 1] = kani::any();
    let len: usize = kani::any_where(|n| *n <= crate::DETAIL + 1);
    let r = crate::Notice::Film.encode(&data[..len]);
    assert_eq!(r.is_some(), len <= crate::DETAIL);
    if let Some(r) = r {
        assert_eq!(usize::from(r[140]), len);
        let i: usize = kani::any_where(|i| *i < crate::DETAIL);
        assert_eq!(r[144 + i], if i < len { data[i] } else { 0 });
    }
}
#[kani::proof]
#[kani::unwind(34)]
fn detail_opt_in() {
    let touch = Touch {
        down: kani::any(),
        area_rate: kani::any(),
        x: kani::any(),
        y: kani::any(),
    };
    let e = Event::Touch(touch);
    let hidden = e.encode(false);
    assert_eq!(hidden[0], if touch.down { 4 } else { 5 });
    for &v in &hidden[1..] {
        assert_eq!(v, 0);
    }
    let visible = e.encode(true);
    assert_eq!(visible[2], u8::from(touch.down));
    assert_eq!(visible[3], touch.area_rate);
    assert_eq!(u16::from_le_bytes([visible[4], visible[5]]), touch.x);
    assert_eq!(u16::from_le_bytes([visible[6], visible[7]]), touch.y);
}
fn pins(reset: u8, irq: u8) -> Config<'static, u8> {
    Config {
        chip: Chip::Goodix,
        irq: Line {
            pin: irq,
            active_low: false,
        },
        reset: Some(Line {
            pin: reset,
            active_low: true,
        }),
        rails: &[],
        clocks: None,
        timeouts: Timeouts::LINUX,
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn distinct_outputs() {
    let [a, b, c]: [u8; 3] = kani::any();
    let line = Line {
        pin: c,
        active_low: kani::any(),
    };
    let rail = Rail {
        supply: Supply::Enable(line),
        delay: core::time::Duration::ZERO,
    };
    let rails = [rail];
    let cfg = Config {
        rails: &rails,
        ..pins(a, b)
    };
    assert_eq!(cfg.valid(), a != b && a != c && b != c);
}
#[kani::proof]
#[kani::unwind(4)]
fn distinct_supplies() {
    let [i, j]: [u8; 2] = kani::any();
    let level = kani::any();
    let make = |index| Rail {
        supply: Supply::Regulator { index, level },
        delay: core::time::Duration::ZERO,
    };
    let rails = [make(i), make(j)];
    let cfg = Config {
        rails: &rails,
        ..pins(1, 2)
    };
    assert_eq!(cfg.valid(), level != 0 && i != j);
}
#[kani::proof]
#[kani::unwind(3)]
fn no_spurious_irq() {
    let mut c = Controller::new(pins(1, 2)).unwrap();
    assert!(!c.armed());
    assert!(c.arm(kani::any()).is_err());
    assert!(c.interrupt(Instant::from_nanos(kani::any())).is_none());
    assert!(!c.wake().held(Instant::ZERO));
}

#[kani::proof]
#[kani::unwind(5)]
fn highest_eligible_clock() {
    let rates: [u64; 3] = kani::any();
    let chosen = crate::Clocks::select(1, 2, &rates)
        .ok()
        .and_then(|c| c.rate);
    if let Some(r) = chosen {
        assert!((1..=crate::CORE_MAX).contains(&r));
        assert!(rates.contains(&r));
    }
    for rate in rates {
        if (1..=crate::CORE_MAX).contains(&rate) {
            assert!(rate <= chosen.unwrap());
        }
    }
}
