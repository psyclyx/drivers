//! Capacity reporting through the real gauge codec and pack curves.
use google_cpm::{
    Error, Invalid,
    battery::health::{Profile, Status},
};
use i2c_model::SimI2c;
use max77779::{Gauge, Sense, Timeouts, record::history::Filter};
use max77779_model::{FG, ModelConfig, NV, WordBank};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn gauge_history_to_health() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(ModelConfig::default().bus());
    let sense = Sense::new(200).unwrap();
    let mut gauge = Gauge::new(FG, sense, Timeouts::LINUX);
    let mut filter = Filter::default();
    let mut design = 0;
    for (cycles, nominal, reported) in [(30, 1520, 1500), (40, 1200, 1520), (50, 1280, 1440)] {
        let r = &mut b.bus.target_mut::<WordBank>(FG).unwrap().device.reg;
        r[0x17] = cycles * 4;
        r[0x18] = 1600;
        r[0x23] = nominal;
        r[0x10] = reported;
        let sample = s.run(gauge.history(&mut b, &s, NV)).unwrap();
        design = u32::try_from(sense.capacity_uah(i32::from(sample.design))).unwrap();
        filter.push(&sample.record().unwrap()).unwrap();
    }
    assert_eq!(design, 4_000_000);
    let fade = filter.finish().unwrap();
    assert_eq!((fade.nominal, fade.reported), (20, 7));
    let r = Profile::linux(4000)
        .report(design, fade.nominal, 50, false)
        .unwrap();
    assert_eq!(
        (r.status, r.percent(), r.index, r.capacity_mah),
        (Status::Marginal, 80, 8000, 3200)
    );
}

#[test]
fn grace_precedes_recalibration_and_threshold_ties() {
    let mut p = Profile::linux(4000);
    p.lower = [0; 10];
    p.replacement = 80;
    let report = |cycles, rec, loss| p.report(4_000_000, loss, cycles, rec).unwrap();
    assert_eq!(report(199, true, 0).status, Status::Learning);
    assert_eq!(report(200, true, 0).status, Status::Recalibrating);
    assert_eq!(report(200, false, 20).status, Status::Replacement);
    assert_eq!(report(200, false, 19).status, Status::Nominal);
    assert_eq!(report(200, false, -27).percent(), 100);
    assert_eq!(report(200, false, 100).percent(), 0);
}

#[test]
fn interpolation_and_final_slope() {
    let mut p = Profile::linux(4000);
    p.lower = [3601, 3500, 3400, 3300, 3200, 3100, 3000, 2900, 2800, 2700];
    for (cycles, expected) in [
        (0, 3601),
        (100, 3601),
        (150, 3551),
        (199, 3502),
        (200, 3500),
        (900, 2800),
        (950, 2750),
        (1000, 2700),
        (1100, 2600),
    ] {
        assert_eq!(
            p.report(4_000_000, 100, cycles, false)
                .unwrap()
                .capacity_mah,
            expected
        );
    }
    // Signed extrapolation cannot wrap a capacity back into range.
    assert_eq!(
        p.report(4_000_000, 100, 65535, false),
        Err(Error::Invalid(Invalid::Profile))
    );
    p.lower = [0; 10];
    p.upper = [4200; 10];
    let over = p.report(4_000_000, -15, 1000, false).unwrap();
    assert_eq!((over.capacity_mah, over.percent()), (4200, 100));
}

#[test]
fn unusable_data() {
    let p = Profile::linux(4000);
    for (design, loss) in [(0, 2), (4_000_000, -28), (4_000_000, 101)] {
        assert_eq!(
            p.report(design, loss, 100, false),
            Err(Error::Invalid(Invalid::Request))
        );
    }
    for cfg in [
        Profile::linux(0),
        Profile {
            upper: [3999; 10],
            ..p
        },
        Profile {
            lower: [4001; 10],
            ..p
        },
        Profile {
            replacement: 81,
            ..p
        },
        Profile { marginal: 101, ..p },
    ] {
        assert_eq!(
            cfg.report(4_000_000, 0, 0, false),
            Err(Error::Invalid(Invalid::Profile))
        );
    }
}

proptest! {
    #[test]
    fn normalize_before_quantizing(pack in 1u16..=u16::MAX,design in 1u32..=u32::MAX,loss in -27i8..=100,cycles in any::<u16>()){
        let p=Profile::linux(pack);
        let r=p.report(design,loss,cycles,false).unwrap();
        let scaled=(100-i128::from(loss))*i128::from(design)/(1000*i128::from(pack));
        let mah=(scaled*i128::from(pack)/100).clamp(i128::from(p.lower[0]),i128::from(pack));
        prop_assert_eq!(i128::from(r.capacity_mah),mah);
        prop_assert_eq!(i128::from(r.index),mah*10_000/i128::from(pack));
        prop_assert_eq!(u16::from(r.percent()),(r.index+50)/100);
    }
}
