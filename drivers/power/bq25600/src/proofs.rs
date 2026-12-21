use crate::wire;
#[kani::proof]
fn ceiling() {
    let mv: u16 = kani::any();
    let (variant, range) = if kani::any() {
        (wire::Variant::Bq25601D, 3847..=4615)
    } else {
        (wire::Variant::Bq25600, 3856..=4624)
    };
    if let Some(code) = variant.voltage_code(mv) {
        assert!(code <= 24);
        assert!(variant.voltage_mv(code) <= mv);
        assert!(code == 24 || variant.voltage_mv(code + 1) > mv);
    } else {
        assert!(!range.contains(&mv));
    }
}
#[kani::proof]
fn status() {
    let s: u8 = kani::any();
    let f: u8 = kani::any();
    let d = wire::Status::decode(s, 0, f, kani::any());
    assert_eq!(
        (d.source << 5)
            | ((d.phase as u8) << 3)
            | ((d.good as u8) << 2)
            | ((d.thermal as u8) << 1)
            | (d.system as u8),
        s
    );
    assert_eq!(
        ((d.live.watchdog() as u8) << 7)
            | ((d.live.boost() as u8) << 6)
            | (d.live.charge() << 4)
            | ((d.live.battery() as u8) << 3)
            | d.live.ntc(),
        f
    );
}

#[kani::proof]
fn parallel_limit() {
    use crate::{Ovp, Profile, Watchdog};
    use charger::{
        Load, Point,
        secondary::{Feed, Grant, Role, Supply},
    };
    let total = Load {
        float_uv: kani::any(),
        charge_ua: kani::any(),
        input_ua: kani::any(),
    };
    let primary = Load {
        float_uv: 3_850_000,
        charge_ua: 0,
        input_ua: 0,
    };
    let feed = Feed {
        supply: Supply::Usb,
        point: Point {
            uv: kani::any(),
            ua: 3_200_000,
        },
    };
    let variant = if kani::any() {
        wire::Variant::Bq25601D
    } else {
        wire::Variant::Bq25600
    };
    let profile = Profile {
        battery_mv: variant.voltage_mv(24),
        input_ma: 3200,
        charge_ma: 3000,
        precharge_ma: 420,
        termination_ma: Some(180),
        watchdog: Watchdog::S40,
        input_mv: 4400,
        ovp: Ovp::V10_5,
    };
    if let Some(g) = Grant::split(Role::Parallel, feed, total, primary)
        && let Ok((p, out)) = crate::parallel::plan_for(variant, profile, g)
    {
        assert!(g.allows(out));
        assert!(p.input_ma % 100 == 0 && p.charge_ma % 60 == 0);
        assert!(p.precharge_ma <= p.charge_ma && p.termination_ma.unwrap() <= p.charge_ma);
        assert!(out.float_uv <= total.float_uv);
        assert!(feed.point.uv > 4_400_000 && feed.point.uv < 10_500_000);
    }
}
