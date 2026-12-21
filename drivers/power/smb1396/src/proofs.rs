use crate::{
    Irq, Limits, Path, Request, Status,
    taper::{Progress, Sample, Taper},
    wire,
};
#[kani::proof]
fn caps() {
    let budget: u32 = kani::any();
    let target: u32 = kani::any();
    let allow: bool = kani::any();
    let paired: bool = kani::any();
    let req = Request {
        target_ua: target,
        budget_ua: budget,
        allow_secondary: allow,
    };
    let plan = Limits::DEVICE.plan(req, paired).unwrap();
    assert!(plan.primary_ua + plan.secondary_ua <= budget);
    assert!(plan.primary_ua <= 5_000_000);
    assert!(!plan.enabled() || plan.primary_ua >= 1_000_000);
    assert!(!plan.dual() || allow && paired && plan.secondary_ua == plan.primary_ua);
    assert!(plan.secondary_ua <= plan.primary_ua);
    assert_eq!(
        wire::input((plan.primary_ua / 50_000) as u8),
        plan.primary_ua
    );
}
#[kani::proof]
fn irq() {
    let a = Irq {
        first: kani::any(),
        second: kani::any(),
    };
    let b = Irq {
        first: kani::any(),
        second: kani::any(),
    };
    assert_eq!(a.union(b).summary(), a.summary() | b.summary());
    assert_eq!(a.summary() & !0x4f, 0);
    let s = Status {
        mode: kani::any(),
        vin: kani::any(),
        fault: kani::any(),
        inputs: kani::any(),
        lines: a,
        enable: kani::any(),
        ..Status::default()
    };
    assert_eq!(s.status1() & !0x23, 0);
    assert_eq!(s.status2() & 0x80 != 0, s.available());
    assert_eq!(
        s.status2() & 1 == 0,
        s.mode & 64 != 0 || s.lines.second & 2 != 0
    );
    assert_eq!(s.switching(), s.mode & 64 != 0 && s.enable & 1 != 0);
    assert_eq!(s.protection() & !a.first, 0);
}
#[kani::proof]
fn convert() {
    let raw: i32 = kani::any();
    if let Ok(ua) = wire::current(raw) {
        assert!((0..=6_350_000).contains(&ua));
        assert_eq!(i64::from(ua), 2_850_000 + i64::from(raw) * 340 / 32);
    }
    let target: u32 = kani::any();
    let req = Request::for_path(Path::Pps(target), target);
    assert!(req.target_ua >= target && req.budget_ua == target);
    let qc = Request::for_path(Path::QuickCharge3(target), target);
    assert!(!qc.allow_secondary);
}
#[kani::proof]
fn taper_step() {
    let sample = Sample {
        voltage_uv: kani::any(),
        charge_ua: kani::any(),
        main_ua: kani::any(),
        cc: kani::any(),
        adaptive: true,
        paired: true,
    };
    let mut p = Progress::default();
    let votes = Taper::LINUX.step(&mut p, sample);
    if let Some(ua) = votes.charge_ua {
        assert!(ua < sample.charge_ua);
        assert!(ua.saturating_sub(sample.main_ua) >= 2_000_000);
        assert_eq!(votes.main_ua.is_some(), votes.single && sample.cc);
    } else {
        assert!(votes.disable);
    }
}

#[kani::proof]
fn grant_ceiling() {
    use crate::secondary::Topology;
    use charger::{
        Load, Point,
        secondary::{Feed, Grant, Supply},
    };
    let topology = if kani::any() {
        Topology::Battery
    } else {
        Topology::System
    };
    let qc: bool = kani::any();
    let feed = Feed {
        supply: if qc {
            Supply::QuickCharge3
        } else {
            Supply::Pps
        },
        point: Point {
            uv: 8_900_000,
            ua: kani::any(),
        },
    };
    let total = Load {
        input_ua: feed.point.ua,
        charge_ua: kani::any(),
        float_uv: 4_300_000,
    };
    let primary = Load {
        input_ua: 300_000,
        charge_ua: 500_000,
        float_uv: 4_200_000,
    };
    if let Some(grant) = Grant::split(topology.role(), feed, total, primary)
        && let Ok((_, dac, load)) = topology.plan(Limits::DEVICE, true, grant)
    {
        assert!(grant.allows(load));
        assert!(load.input_ua + primary.input_ua <= total.input_ua);
        assert!(load.charge_ua + primary.charge_ua <= total.charge_ua);
        assert_eq!(
            load.charge_ua,
            if topology == Topology::System {
                0
            } else {
                2 * load.input_ua
            }
        );
        assert_eq!(load.input_ua, dac.primary_ua + dac.secondary_ua);
        assert!(!qc || !dac.dual());
    }
}
