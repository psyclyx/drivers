//! Connector limits, fixed-point truncation and the first-light delay.
use dsi_model::CLIENT;
use hw::time::ms;
use mdss_panel::{
    Controller, Error, Invalid,
    backlight::{Curve, Point, Scale},
};
use mdss_panel_model::{Chip, bus, config};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn normal_and_extended_curve() {
    let curve = Curve {
        normal: Point {
            brightness: 300,
            level: 400,
        },
        peak: Point {
            brightness: 500,
            level: 450,
        },
    };
    assert_eq!(curve.level(300, Scale::FULL), Ok(400));
    assert_eq!(curve.level(299, Scale::FULL), Ok(398));
    // Half way through the extended range the integer correction adds two.
    assert_eq!(curve.level(400, Scale::FULL), Ok(427));
    assert_eq!(curve.level(550, Scale::FULL), Ok(439));
    assert_eq!(
        curve.level(
            390,
            Scale {
                thermal: 300,
                ..Scale::FULL
            }
        ),
        Ok(400)
    );
    let invalid = Curve {
        normal: curve.peak,
        peak: curve.normal,
    };
    assert_eq!(invalid.level(8, Scale::FULL), Err(Invalid::Level.into()));
    let invalid = Curve {
        peak: Point {
            brightness: 300,
            level: 480,
        },
        ..curve
    };
    assert_eq!(invalid.level(0, Scale::FULL), Err(Invalid::Level.into()));
    let low = Curve {
        normal: Point {
            brightness: 257,
            level: 1,
        },
        peak: Point {
            brightness: 512,
            level: 512,
        },
    };
    assert_eq!(low.level(1, Scale::FULL), Ok(1));
    assert_eq!(
        low.level(
            1,
            Scale {
                gain: 512,
                ..Scale::FULL
            }
        ),
        Ok(0)
    );
}

#[test]
fn cancelled_preparation_repeats_only_for_nonzero_brightness() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = bus(Chip::Nt36672c);
    let mut cfg = config();
    let curve = Curve::identity(1000);
    cfg.dcs_light = Some((CLIENT, 500));
    let mut panel = Controller::new(&cfg).unwrap();
    assert_eq!(
        s.run(panel.prepare_level(&s, 10, curve, Scale::FULL)),
        Err(Error::Invalid(Invalid::State))
    );
    panel.prepared(&s);
    s.run(panel.enable(&mut bus, &s)).unwrap();
    s.run(panel.post_enable(&mut bus, &s)).unwrap();
    let mark = s.now();
    assert_eq!(
        s.run(panel.prepare_level(&s, 501, curve, Scale::FULL)),
        Err(Invalid::Level.into())
    );
    assert_eq!(
        s.run(panel.prepare_level(
            &s,
            490,
            curve,
            Scale {
                sv: 0,
                ..Scale::FULL
            }
        )),
        Ok(0)
    );
    assert_eq!(s.now(), mark);
    assert!(
        s.run_within(ms(1), panel.prepare_level(&s, 101, curve, Scale::FULL))
            .is_none()
    );
    let mark = s.now();
    let applied = s
        .run(panel.prepare_level(
            &s,
            101,
            curve,
            Scale {
                gain: 512,
                ..Scale::FULL
            },
        ))
        .unwrap();
    assert_eq!(applied, 50);
    s.run(panel.brightness(&mut bus, &s, applied)).unwrap();
    assert_eq!(s.now().since(mark), cfg.light_delay);
    let mark = s.now();
    assert_eq!(
        s.run(panel.prepare_level(&s, 450, curve, Scale::FULL)),
        Ok(450)
    );
    assert_eq!(s.now(), mark);
}

proptest! {
    #[test]
    fn clipped_identity(input in any::<u16>(),max in 1u16..=u16::MAX,thermal in any::<u16>(),gain in any::<u16>(),sv in any::<u16>()){
        let scale=Scale{thermal,gain,sv};
        let level=Curve::identity(max).level(input,scale).unwrap();
        let allowed=input.min(thermal).min(max);
        let expected=u64::from(allowed)*u64::from(gain.min(1024))/1024*u64::from(sv)/65535;
        prop_assert_eq!(u64::from(level),expected);
        prop_assert!(level<=allowed);
    }
    #[test]
    fn segments_never_exceed_electrical_maximum(
        n in any::<u16>(), x in any::<u16>(),y in any::<u16>(),p in any::<u16>(),q in any::<u16>()
    ){
        let curve=Curve{normal:Point{brightness:x,level:y},peak:Point{brightness:p,level:q}};
        let out=curve.level(n,Scale::FULL);
        let valid=x>0&&y>0&&x<=p&&y<=q&&(x<p||y==q);
        prop_assert_eq!(out.is_ok(),valid);
        if let Ok(level)=out{
            prop_assert!(level<=q);
            prop_assert_eq!(level==0,n==0);
            if n<=x {prop_assert!(level<=y);}
        }
    }
}
