//! ECT overlays, Q10 arithmetic and firmware governor handoff.
use ect::{Ect, Range};
use ect_model::{block, image, pid, ranges};
use gs_tmu::{
    Controller, Error, Fault, Invalid, Trip,
    calibration::{Calibration, Threshold},
    governor::Parameter,
    pi::{Early, Gains, Pi, Selection},
};
use gs_tmu_model::Plugin;
use hw::{NopHal, hal::block_on};
use proptest::prelude::*;
const G: Gains = Gains {
    over: 80,
    under: 12,
    integral: 5,
    max_q10: 2048,
    cutoff: 6,
    sustainable: 1000,
};
const S: Selection = Selection {
    stepwise: false,
    pi: Some((G, Some(Early { offset: 2, gain: 7 }))),
    temperature_table: true,
    hard_limit: true,
};
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected delay"))
}
const TRIP: Trip = Trip {
    threshold: 50,
    hysteresis: 3,
    interrupt: true,
};
#[test]
fn apply() {
    let band = |lower, flags| Range {
        lower,
        upper: lower + 9,
        maximum: 700,
        trip: 1,
        flags,
    };
    let raw = image(&[(
        "THERMAL",
        block(
            1,
            &[("cluster", ranges(&[band(40, 0), band(50, 0), band(60, 1)]))],
        ),
    )]);
    let c = Calibration::ranges(Ect::new(&raw).unwrap(), "cluster").unwrap();
    assert_eq!(c.bands[1].unwrap().maximum, 700);
    let latch = c.hotplug.unwrap();
    assert_eq!(latch, Threshold { on: 60, off: 50 });
    let mut hot = false;
    for (temp, expected) in [(59, false), (60, true), (50, true), (49, false)] {
        hot = latch.active(hot, temp);
        assert_eq!(hot, expected);
    }
    let mut slots = [None; 8];
    slots[0] = Some(TRIP);
    slots[2] = Some(Trip {
        interrupt: false,
        ..TRIP
    });
    slots[7] = Some(TRIP);
    let offsets = [-2500, 5000, 0, 0, 0, 0, 0, 1000];
    let calibrated = c.trips(&slots, offsets).unwrap();
    assert_eq!(
        calibrated[0],
        Some(Trip {
            threshold: 37,
            ..TRIP
        })
    );
    assert_eq!(calibrated[1], None);
    assert_eq!(
        calibrated[2],
        Some(Trip {
            threshold: 60,
            interrupt: false,
            ..TRIP
        })
    );
    assert_eq!(calibrated[7].unwrap().threshold, 51);
    assert_eq!(c.trips(&slots, offsets).unwrap(), calibrated);
    assert_eq!(slots[0], Some(TRIP));
    assert_eq!(c.trips(&slots, [i32::MAX; 8]), Err(Invalid::Trip.into()));
    assert_eq!(c.trips(&slots, [-39_000; 8]), Err(Invalid::Trip.into()));
    let mut fw = Plugin::new(1);
    let mut dev = Controller::new(1).unwrap();
    run(dev.start(&mut fw, &NopHal)).unwrap();
    let mut z = dev.zone(&mut fw, &NopHal, 0).unwrap();
    run(z.configure(&calibrated)).unwrap();
    run(z.select(S)).unwrap();
    run(z.select(Selection::default())).unwrap();
    assert_eq!(fw.sensors[0].mask, 0x81);
    assert_eq!(fw.sensors[0].thresholds, [37, 0, 60, 0, 0, 0, 0, 51]);
}

#[test]
fn overlay() {
    let params = pid(
        &[51, 82],
        &[
            ("K_PO", 32),
            ("k_i", -1),
            ("i_max", 8192),
            ("integral_cutoff", -4),
            ("p_control_t", 4000),
            ("hotplug_in_threshold", 85),
            ("hotplug_out_threshold", 90),
            ("limited_frequency", 720_000),
            ("limited_threshold", 81),
            ("limited_threshold_release", 76),
        ],
    );
    let raw = image(&[("PIDTM", block(1, &[("soc", params)]))]);
    let c = Calibration::pid(Ect::new(&raw).unwrap().pid("soc").unwrap(), G).unwrap();
    assert_eq!(
        c.gains,
        Some(Gains {
            over: 32,
            max_q10: 8192,
            cutoff: -4,
            sustainable: 4000,
            ..G
        })
    );
    assert_eq!(c.hotplug, Some(Threshold { on: 90, off: 85 }));
    let l = c.limit.unwrap();
    assert_eq!(l.khz, 720_000);
    assert!(l.threshold.active(false, 81));
    assert_eq!(c.bands[1].unwrap().celsius, 82);
}
#[test]
fn malformed() {
    let raw = image(&[(
        "PIDTM",
        block(
            1,
            &[
                ("zero", pid(&[77], &[("k_i", 0)])),
                ("duplicate", pid(&[77], &[("k_i", 7), ("K_I", 3)])),
                ("threshold", pid(&[256], &[])),
                ("count", pid(&[55; 9], &[])),
                ("cap", pid(&[99], &[("limited_frequency", 1000)])),
            ],
        ),
    )]);
    let e = Ect::new(&raw).unwrap();
    for key in ["zero", "duplicate", "threshold", "count", "cap"] {
        assert!(Calibration::pid(e.pid(key).unwrap(), G).is_err());
    }
    assert_eq!(
        Calibration::ranges(e, "none"),
        Err(Fault::Table(ect::Error::Missing).into())
    );
}
#[test]
fn commit() {
    let mut dev = Controller::new(1).unwrap();
    let mut fw = Plugin::new(1);
    run(dev.start(&mut fw, &NopHal)).unwrap();
    let mut zone = dev.zone(&mut fw, &NopHal, 0).unwrap();
    let bad = Selection {
        pi: Some((Gains { integral: 0, ..G }, None)),
        ..S
    };
    assert_eq!(run(zone.select(bad)), Err(Invalid::Governor.into()));
    gs_acpm_model::with_queue::<4>(|mut queue| {
        let mut zone = dev.zone(&mut queue, &NopHal, 0).unwrap();
        let f = zone.select(S);
        hw::testing::assert_send(&f);
        println!("select {}", size_of_val(&f));
    });
    assert_eq!(fw.log.len(), 1);
    for at in 0..7 {
        let mut dev = Controller::new(1).unwrap();
        let mut fw = Plugin::new(1);
        run(dev.start(&mut fw, &NopHal)).unwrap();
        fw.fail = Some((1 + at, 4));
        let mut zone = dev.zone(&mut fw, &NopHal, 0).unwrap();
        assert_eq!(run(zone.select(S)), Err(Error::Device(Fault::Status(4))));
        assert_eq!(run(zone.parameter(Parameter::Selection)), Ok(0));
        run(zone.select(S)).unwrap();
        assert_eq!(run(zone.parameter(Parameter::Selection)), Ok(30));
        assert_eq!(run(zone.parameter(Parameter::Limit)), Ok(2));
        assert_eq!(run(zone.parameter(Parameter::EarlyGain)), Ok(7));
        assert_eq!(run(zone.parameter(Parameter::Over)), Ok(80));
    }
}
#[test]
fn saturation() {
    let mut p = Pi::new(G).unwrap();
    assert_eq!(p.update(true, 115_000, None, 70_000, 9000).mw, 0);
    for _ in 0..15 {
        assert_eq!(p.update(true, 115_000, None, 70_000, 9000).mw, 0);
    }
    assert_eq!(p.update(true, 70_000, None, 70_000, 9000).mw, 0);
    let cool = p.update(true, 39_999, Some(40_000), 70_000, 9000);
    assert!(!cool.active);
    assert_eq!(cool.mw, 9000);
    let on = p.update(true, 40_000, Some(40_000), 70_000, 9000);
    assert!(on.active);
    assert_eq!(on.mw, 3407);
    assert_eq!(p.update(false, 99_000, None, 70_000, 9000).mw, 9000);
    for gain in [1, 2_097_151] {
        let mut p = Pi::new(Gains {
            integral: gain,
            over: gain,
            under: gain,
            max_q10: i32::MAX as u32,
            sustainable: u32::MAX,
            ..G
        })
        .unwrap();
        for (t, target) in [(i32::MAX, i32::MIN), (i32::MIN, i32::MAX)] {
            assert!(p.update(true, t, None, target, 99).mw <= 99);
        }
    }
}
proptest! {
    #[test]
    fn reference(ki in 1..500u32, max in 0..50_000u32, cut in -30..40i32, target in 10_000..90_000i32,
        ceiling in 0..100_000u32, sequence in proptest::collection::vec(-10_000..140_000i32,1..60)){
        let mut p=Pi::new(Gains{integral:ki,max_q10:max,cutoff:cut,..G}).unwrap();
        let coefficient=i128::from(ki)*1024;
        let hi=i128::from(max)*1024;
        let lo=-1_024_000;
        let mut sum=hi*1024/coefficient;
        for t in sequence{
            let e=i128::from((target-t)/1000)*1024;
            let prop=(if e<0{80}else{12})*e;
            let mut term=(coefficient*sum)>>10;
            if e<i128::from(cut)*1024{
                let next=term+((coefficient*e)>>10);
                term=next.clamp(lo,hi);
                sum=if next>hi||next<=lo{term*1024/coefficient}else{sum+e};
            }
            let expected=(1000+((prop+term)>>10)).clamp(0,i128::from(ceiling));
            prop_assert_eq!(i128::from(p.update(true,t,None,target,ceiling).mw),expected);
        }
    }
}
