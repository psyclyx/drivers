//! Energy model, ECT leakage bins, power and load.
use clock::OperatingPoint;
use ect::Ect;
use ect_model::{block, image, words};
use gs_cooling::{
    Invalid, Levels,
    power::{Dynamic, Energy, Leakage, Power, Sample, dynamic, load},
};
use gs_cooling_model::{POINTS, config};
use proptest::prelude::*;

const SAMPLE: Sample = Sample {
    current_khz: 1_000_000,
    temperature_mc: 80_000,
    online: 2,
};
fn parameters() -> Vec<u8> {
    image(&[(
        "GEN",
        block(
            1,
            &[
                ("DTM_PWR_Coeff", words(&[2, 2, 210, 170, 130, 90])),
                (
                    "VT",
                    words(&[
                        3,
                        3,
                        0,
                        (-10i32).cast_unsigned(),
                        80,
                        700,
                        200,
                        400,
                        800,
                        600,
                        800,
                    ]),
                ),
                (
                    "ASV",
                    words(&[
                        3,
                        3,
                        0,
                        0,
                        0,
                        0,
                        0,
                        10_000,
                        (-2i32).cast_unsigned(),
                        100,
                        20_000,
                    ]),
                ),
            ],
        ),
    )])
}
fn leakage(ect: Ect<'_>, group: u8, ratio: u32) -> Leakage<'_> {
    Leakage::new(
        ect.parameters("VT").unwrap(),
        ect.parameters("ASV").unwrap(),
        group,
        ratio,
    )
    .unwrap()
}
#[test]
fn ect_bins() {
    let data = parameters();
    let e = Ect::new(&data).unwrap();
    let coeff = Dynamic::coefficient(e, 2).unwrap();
    assert_eq!(coeff, Dynamic::Coefficient(130));
    assert!(Dynamic::coefficient(e, 4).is_err());
    let leak = leakage(e, 5, 100);
    assert_eq!(leak.milliwatts(0, i32::MIN), Ok(20));
    assert_eq!(leak.milliwatts(799_999, 90_000), Ok(40));
    assert_eq!(leak.milliwatts(800_000, 79_999), Ok(122));
    assert_eq!(leak.milliwatts(u32::MAX, i32::MAX), Ok(163));
    assert_eq!(leakage(e, 5, 0).milliwatts(800_000, 80_000), Ok(65));
    assert_eq!(leakage(e, 16, 0).milliwatts(800_000, 80_000), Ok(0));
    let p = Power::new(config().levels, 4, coeff, Some(leak)).unwrap();
    assert_eq!(p.per_core(1_000_000), Ok(83));
    assert_eq!(p.requested(SAMPLE, 135), Ok(112 + 97));
    assert_eq!(p.state_power(1, SAMPLE), Ok(4 * 83 + 97));
    assert_eq!(p.power_state(4 * 83 + 97, SAMPLE), Ok(1));
    assert_eq!(p.power_state(4 * 83 + 101, SAMPLE), Ok(0));
    assert_eq!(p.power_state(0, SAMPLE), Ok(2));
    assert_eq!(
        p.requested(
            Sample {
                current_khz: 1_001_000,
                ..SAMPLE
            },
            0
        ),
        Err(Invalid::Level.into())
    );
    assert_eq!(
        p.requested(
            Sample {
                online: 0,
                ..SAMPLE
            },
            0
        ),
        Ok(0)
    );
    assert_eq!(
        p.requested(
            Sample {
                current_khz: 0,
                ..SAMPLE
            },
            125
        ),
        Ok(0)
    );
    assert_eq!(p.requested(SAMPLE, 201), Err(Invalid::Load.into()));
    assert_eq!(
        p.state_power(
            0,
            Sample {
                online: 5,
                ..SAMPLE
            }
        ),
        Err(Invalid::Load.into())
    );
}
#[test]
fn energy_profile() {
    let profile = [
        Energy {
            khz: 450_000,
            microwatts: 11_590,
        },
        Energy {
            khz: 950_000,
            microwatts: 85_111,
        },
        Energy {
            khz: 1_300_000,
            microwatts: 207_999,
        },
    ];
    let p = Power::new(config().levels, 2, Dynamic::Profile(&profile), None).unwrap();
    assert_eq!(p.per_core(1), Ok(11));
    assert_eq!(p.per_core(950_000), Ok(85));
    assert_eq!(p.per_core(950_001), Ok(207));
    assert_eq!(p.per_core(u32::MAX), Ok(207));
    assert_eq!(p.power_state(23, SAMPLE), Ok(2));
    assert_eq!(p.power_state(24, SAMPLE), Ok(1));
    assert_eq!(p.power_state(172, SAMPLE), Ok(0));
    assert_eq!(p.power_state(u32::MAX, SAMPLE), Ok(0));
    for bad in [
        &[][..],
        &[profile[0], profile[0]],
        &[profile[1], profile[0]],
    ] {
        assert!(Power::new(config().levels, 2, Dynamic::Profile(bad), None).is_err());
    }
}
#[test]
fn malformed() {
    let f = POINTS[0];
    for points in [
        &[][..],
        &[f, f],
        &[POINTS[1], f],
        &[OperatingPoint { uv: 0, ..f }],
        &[OperatingPoint { khz: 0, ..f }],
    ] {
        assert_eq!(Levels::new(points), Err(Invalid::Table.into()));
    }
    assert!(Power::new(config().levels, 0, Dynamic::Coefficient(1), None).is_err());
    assert!(Power::new(config().levels, 1, Dynamic::Coefficient(0), None).is_err());
    assert_eq!(
        dynamic(
            u32::MAX,
            OperatingPoint {
                uv: u32::MAX,
                khz: u32::MAX
            }
        ),
        Err(Invalid::Power.into())
    );
    let data = parameters();
    let e = Ect::new(&data).unwrap();
    assert!(
        Leakage::new(
            e.parameters("ASV").unwrap(),
            e.parameters("VT").unwrap(),
            0,
            1
        )
        .is_err()
    );
    assert!(
        Leakage::new(
            e.parameters("VT").unwrap(),
            e.parameters("DTM_PWR_Coeff").unwrap(),
            0,
            1
        )
        .is_err()
    );
}
proptest! {
    #[test]
    fn scaling(khz in 0..2_500_000u32, coefficient in 1..500u32,percent in 0..=200u32, budget in 0..1500u32){
        let p=Power::new(config().levels,2,Dynamic::Coefficient(coefficient),None).unwrap();
        let mw=POINTS.map(|pt|{
            let mhz=u64::from(pt.khz/1000);
            let mv=u64::from(pt.uv/1000);
            (u64::from(coefficient)*mhz*mv*mv/1_000_000_000) as u32
        });
        let expected=if khz>1_000_000{0}else{usize::from(khz<=500_000)+1};
        prop_assert_eq!(p.per_core(khz),Ok(mw[expected]));
        prop_assert_eq!(p.requested(SAMPLE,percent),Ok(mw[1]*percent/100));
        let state=mw.iter().rposition(|&v|v>=budget/2).unwrap_or(0);
        prop_assert_eq!(p.power_state(budget,SAMPLE),Ok(state as u32));
    }
    #[test]
    fn busy(elapsed in any::<u64>(),idle in any::<u64>()){
        let expected=if elapsed==0{0}else{100*u128::from(elapsed.saturating_sub(idle))/u128::from(elapsed)};
        prop_assert_eq!(u128::from(load(elapsed,idle)),expected);
    }
    #[test]
    fn static_bins(group in 0..=15u8,ratio in 1..=250u32, uv in 600_000..1_000_000u32,temp in -40_000..150_000i32){
        let data=parameters();
        let e=Ect::new(&data).unwrap();
        let g=u32::from(group);
        let coeff=if uv<800_000{100}else{(20_000+100*g-2*g*g)/100};
        let value=200+u32::from(uv>=800_000)*400+u32::from(temp>=80_000)*200;
        prop_assert_eq!(leakage(e,group,ratio).milliwatts(uv,temp),Ok(ratio*coeff*value/100_000));
    }
}

// Exercise every pair independently of the 128-bit division. A single
// application of this grid is several million interpreter iterations.
#[cfg(not(miri))]
#[test]
fn nominal_power_grid() {
    for mhz in 0..=u32::from(u8::MAX) {
        let point = OperatingPoint {
            khz: mhz * 1000,
            uv: 1_000_000,
        };
        for coefficient in 0..=u32::from(u16::MAX) {
            assert_eq!(dynamic(coefficient, point), Ok(mhz * coefficient / 1000));
        }
    }
}
