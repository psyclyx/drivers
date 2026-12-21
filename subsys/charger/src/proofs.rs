use crate::{Envelope, Input, Limits, Point, pd::Contract};
use usb_pd::power::{Draw, Offer, Request};

fn arbitrary() -> Limits {
    Limits {
        max_uv: kani::any(),
        max_ua: kani::any(),
        max_uw: kani::any(),
    }
}
#[kani::proof]
fn intersection() {
    let a = arbitrary();
    let b = arbitrary();
    let limit = a.intersect(b);
    assert_eq!(limit, b.intersect(a));
    assert!(limit.max_uv <= a.max_uv && limit.max_uv <= b.max_uv);
    assert!(limit.max_ua <= a.max_ua && limit.max_ua <= b.max_ua);
    assert!(limit.max_uw <= a.max_uw && limit.max_uw <= b.max_uw);
}
#[kani::proof]
fn zero_grid() {
    let p = Point {
        uv: kani::any(),
        ua: kani::any(),
    };
    let mut e = Envelope {
        input: Input::Usb,
        min_uv: 1,
        step_uv: 0,
        step_ua: kani::any(),
        limits: arbitrary(),
    };
    assert!(!e.allows(p));
    assert_eq!(e.floor(p), None);
    e.step_uv = kani::any();
    e.step_ua = 0;
    assert!(!e.allows(p));
    assert_eq!(e.floor(p), None);
}
#[kani::proof]
fn contract_units() {
    let mv = kani::any::<u32>();
    let ma = kani::any::<u32>();
    let c = Contract {
        offer: Offer::Pps {
            min: 3300,
            max: 11000,
            ma: 3000,
            limited: false,
        },
        request: Request {
            draw: Draw::Pps(mv, ma),
            position: 3,
            usb: true,
            no_suspend: true,
            mismatch: false,
        },
    };
    if let Some(p) = c.point() {
        assert_eq!(p.uv as u64, mv as u64 * 1000);
        assert_eq!(p.ua as u64, ma as u64 * 1000);
    } else {
        assert!(mv > u32::MAX / 1000 || ma > u32::MAX / 1000);
    }
}
#[kani::proof]
fn power_budget() {
    let p = Point {
        uv: 5_000_000,
        ua: kani::any(),
    };
    let watts = kani::any::<u8>() as u32;
    let l = Limits {
        max_uw: watts * 1_000_000,
        ..arbitrary()
    };
    let fits = p.uv <= l.max_uv && p.ua <= l.max_ua && p.ua != 0 && p.ua <= watts * 200_000;
    assert_eq!(l.allows(p), fits);
}

#[kani::proof]
fn pack_percentage() {
    let v: u32 = kani::any();
    let charge: u16 = kani::any();
    if let Some(p) = crate::Pack::new(v, kani::any(), kani::any(), charge) {
        assert!(v > 0 && p.soc() <= 10_000);
        assert!(p.percent() <= 100);
        let basis = u16::from(p.percent()) * 100;
        assert!(basis <= charge && charge - basis < 100);
    } else {
        assert!(v == 0 || charge > 10_000);
    }
}

fn load() -> crate::Load {
    crate::Load {
        input_ua: kani::any(),
        charge_ua: kani::any(),
        float_uv: kani::any(),
    }
}
fn branch() -> crate::secondary::Role {
    use crate::secondary::Role;
    if kani::any() {
        Role::System
    } else if kani::any() {
        Role::Parallel
    } else {
        Role::Battery
    }
}
#[kani::proof]
fn exact_partition() {
    use crate::secondary::{Feed, Grant, Role, Supply};
    let total = load();
    let main = load();
    let role = branch();
    let feed = Feed {
        supply: Supply::Pps,
        point: Point {
            uv: kani::any(),
            ua: kani::any(),
        },
    };
    if let Some(g) = Grant::split(role, feed, total, main) {
        let left = g.remaining();
        assert_eq!(main.input_ua + left.input_ua, total.input_ua);
        assert!(total.input_ua <= feed.point.ua && left.input_ua != 0);
        assert!(main.charge_ua + left.charge_ua <= total.charge_ua);
        assert_eq!(left.charge_ua == 0, role == Role::System);
        assert!(g.allows(left));
    }
}
#[kani::proof]
fn quantized_within_grant() {
    use crate::secondary::{Feed, Grant, Role, Supply};
    let total = load();
    let primary = load();
    let role = branch();
    let feed = Feed {
        supply: Supply::Usb,
        point: Point {
            uv: kani::any(),
            ua: kani::any(),
        },
    };
    let actual = load();
    if let Some(g) = Grant::split(role, feed, total, primary)
        && g.allows(actual)
    {
        assert!(primary.input_ua + actual.input_ua <= total.input_ua);
        assert!(primary.charge_ua + actual.charge_ua <= total.charge_ua);
        assert!(actual.float_uv <= total.float_uv);
        assert_eq!(actual.charge_ua == 0, role == Role::System);
    }
}
