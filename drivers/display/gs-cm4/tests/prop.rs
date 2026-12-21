//! Published mode, brightness, sequence and timing invariants.
use dsi_model::CHANNEL;
use gs_cm4::{
    Hbm, Idle, Insertion, Mode, Operation, Rate, Resolution, Revision, Scan, Settings, Te, Te2,
    command::{Group, manual},
    mode::{binned, dbi, opr},
};
use proptest::prelude::*;
#[test]
fn picture_parameters() {
    for (resolution, delay, increment, decrement, bpg) in [
        (Resolution::Wqhd, 577, 1130, 8, 522),
        (Resolution::Fhd, 496, 977, 6, 698),
    ] {
        let c = resolution.compression();
        let b = c.pack().unwrap();
        let word = |index: usize| u16::from_be_bytes([b[index], b[index + 1]]);
        assert_eq!(b[0], 0x12);
        assert_eq!(word(6), c.geometry.height);
        assert_eq!(word(8), c.geometry.width);
        assert_eq!(word(10), 42);
        assert_eq!(word(12), word(8) / 2);
        assert_eq!(word(14), word(12));
        assert_eq!(word(16), 512);
        assert_eq!(word(18), delay);
        assert_eq!(word(22), increment);
        assert_eq!(word(24), decrement);
        assert_eq!(word(28), 600);
        assert_eq!(word(30), bpg);
        assert_eq!(word(34), 4336);
    }
}
#[test]
fn modes_and_sequences() {
    let fixed = [
        Rate::Hz1,
        Rate::Hz10,
        Rate::Hz30,
        Rate::Hz60,
        Rate::Hz80,
        Rate::Hz120,
    ];
    for (rate, code) in fixed.into_iter().zip([7, 3, 2, 1, 4, 0]) {
        assert_eq!(manual(rate, false), Ok(code));
    }
    for (rate, code) in fixed.into_iter().zip([0x1f, 0x1b, 0x19, 0x18]) {
        assert_eq!(manual(rate, true), Ok(code));
    }
    for scan in fixed.into_iter().map(Scan::Fixed).chain([
        Scan::Variable(Te::Hz240),
        Scan::Variable(Te::Hz120),
        Scan::LowPower,
    ]) {
        for resolution in [Resolution::Wqhd, Resolution::Fhd] {
            let mode = Mode { resolution, scan };
            let link = mode.link(CHANNEL);
            link.validate().unwrap();
            assert_eq!(link.mode.vrefresh(), u32::from(mode.rate() as u8));
            assert!(link.active_rate().unwrap() <= 1_288_000_000);
        }
        let mut s = Settings::new(Mode {
            resolution: Resolution::Wqhd,
            scan,
        });
        if s.mode.low_power() {
            continue;
        }
        for (revision, hbm, operation, insertion) in [
            (Revision::Proto1, Hbm::On, Operation::High, Insertion::Off),
            (
                Revision::Dvt1,
                Hbm::FlatZ,
                Operation::High,
                Insertion::Auto(Idle::Hz30),
            ),
            (
                Revision::Dvt11,
                Hbm::On,
                Operation::Normal,
                Insertion::Auto(Idle::Hz10),
            ),
            (
                Revision::Pvt,
                Hbm::Off,
                Operation::High,
                Insertion::Manual(Rate::Hz10),
            ),
        ] {
            s.features.hbm = hbm;
            s.features.operation = operation;
            s.features.insertion = insertion;
            let result = Group::features(s, revision, None);
            assert_eq!(result.is_ok(), s.validate().is_ok());
            if let Ok(group) = result {
                assert_eq!(group.packets().last(), Some([0xf7, 15].as_slice()));
            }
        }
    }
}
#[test]
fn revision_boundaries() {
    assert_eq!(Revision::from_id(0x22a4_040a), Revision::Evt1);
    assert_eq!(Revision::from_id(0x0400), Revision::Proto11);
    assert_eq!(Revision::from_id(0xa000), Revision::Mp);
    assert_eq!(Revision::Proto1.levels(), (186, 3406, 1800));
    assert_eq!(Revision::Mp.levels(), (176, 3271, 2050));
    assert_eq!(dbi(Rate::Hz80, 4), 0);
    assert_eq!(dbi(Rate::Hz80, 5), 1);
    assert_eq!(Idle::minimum(5), Some(Idle::Hz10));
    assert_eq!(Idle::minimum(31), None);
}
proptest! {
    #[test]
    fn brightness(level in any::<u16>(),raw in any::<u16>(),temp in any::<i32>()){
        let v=match level{0..=240=>176,241..=686=>365,_=>758};
        prop_assert_eq!(binned(level),v);
        prop_assert_eq!(opr(raw).map(f64::from),(raw<=1023).then(||(f64::from(raw)*100./1023.).round()));
        let mut settings=Settings::new(Mode{resolution:Resolution::Wqhd,scan:Scan::Variable(Te::Hz240)});
        settings.brightness=level;
        for (revision,min) in [(Revision::Proto1,186),(Revision::Proto11,184),(Revision::Mp,176)]{
            prop_assert_eq!(settings.dbv(revision),(level!=0).then_some(level.max(min)));
        }
        let code=Revision::Latest.compensation(temp);
        let expected=((f64::from(temp)/1000.).round()-10.).clamp(10.,49.);
        prop_assert!((f64::from(code)-expected).abs()<0.1);
    }
    #[test]
    fn timeline(expected in any::<u64>(),now in any::<u64>(), interval_us in any::<u32>(),high in any::<bool>()){
        let settings=Settings::new(Mode{resolution:Resolution::Fhd,scan:Scan::Variable(if high{Te::Hz240}else{Te::Hz120})});
        let timing=gs_cm4::sync::Presentation{expected:hw::Instant::from_nanos(expected),interval_us};
        let delay=timing.delay(settings,hw::Instant::from_nanos(now),hw::time::ms(2)).unwrap();
        prop_assert!(delay<=hw::time::us(6167));
        if !high|| (interval_us!=0 && interval_us<4166) {prop_assert!(delay.is_zero());}
    }
    #[test]
    fn pulse(rising in 0u16..5000,falling in 0u16..5000){
        let result=Group::te2(Te2::Changeable,rising,falling);
        prop_assert_eq!(result.is_ok(),rising<falling&&falling<4096);
        if let Ok(group)=result{
            let p=group.packets().nth(5).unwrap();
            prop_assert_eq!(&p[1..3],&rising.to_be_bytes());prop_assert_eq!(&p[3..5],&falling.to_be_bytes());
        }
    }
}
