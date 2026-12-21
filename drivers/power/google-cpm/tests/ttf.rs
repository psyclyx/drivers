//! Independently observed time-to-full, power scaling and session learning.
use google_cpm::{
    Error, Invalid,
    battery::{
        Adapter, Config, MultiStep, Table,
        ttf::{Activity, Bin, Estimate, History, Input, Power, Reference, Rest, Session},
    },
};
use proptest::prelude::*;

fn profile() -> MultiStep<'static> {
    MultiStep::new(
        Table {
            temperatures_mc: &[0, 40_000, 50_000],
            voltages_uv: &[4_000_000, 4_200_000, 4_400_000, 4_600_000],
            rates: &[100, 80, 50, 10, 40, 0, 0, 0],
            cycles: &[],
            topoff_ma: &[],
        },
        Config::LINUX,
        4000,
        0,
    )
    .unwrap()
}
fn input() -> Input {
    Input {
        adapter: Adapter {
            voltage: 80,
            amperage: 30,
        },
        measured: Activity::default(),
        vote_ua: 0,
        rest: None,
    }
}
fn power() -> Power {
    profile().prediction(0, 0, input()).unwrap()
}
fn baseline() -> Reference<'static> {
    // Exactly 40 mAh per percentage point, or 2 A over 72 s.
    Reference::new(4040, &[(100, 72)]).unwrap()
}

#[test]
fn qualification() {
    assert!(Reference::new(4000, &[]).is_err());
    assert!(Reference::new(0, &[(100, 1)]).is_err());
    assert!(Reference::new(4000, &[(99, 1)]).is_err());
    assert!(Reference::new(4000, &[(81, 2), (80, 3), (100, 2)]).is_err());
    assert!(Reference::new(4000, &[(98, 2), (100, 0)]).is_err());
    let table = Reference::new(4040, &[(50, 72), (100, 100)]).unwrap();
    assert_eq!(
        table.point(50),
        Some(Bin {
            seconds: 72,
            charge_mah: 2000
        })
    );
    assert_eq!(
        table.point(51),
        Some(Bin {
            seconds: 100,
            charge_mah: 2040
        })
    );
    assert_eq!(table.point(101), None);
    assert!(Session::new(101).is_err());
    let model = profile();
    assert!(model.prediction(1, 1, input()).is_err());
    assert!(model.prediction(2, 0, input()).is_err());
    assert_eq!(model.prediction(0, 3, input()).unwrap().current(100), 2000);
    assert_eq!(model.prediction(0, 2, input()).unwrap().current(100), 2000);
    let session = Session::new(99).unwrap();
    let history = History::default();
    assert_eq!(
        history.estimate(table, power(), &session, 9800, 9600),
        Err(Error::Invalid(Invalid::Request))
    );
    assert!(
        history
            .estimate(table, power(), &session, 10_000, 10_001)
            .is_err()
    );
    assert_eq!(
        history.estimate(table, power(), &session, 10_000, 10_000),
        Ok(Estimate::default())
    );
    let dead = Input {
        adapter: Adapter::default(),
        ..input()
    };
    assert!(
        history
            .estimate(
                table,
                model.prediction(0, 0, dead).unwrap(),
                &session,
                9500,
                9600
            )
            .is_err()
    );
}

#[test]
fn average() {
    let mut measured = Activity::default();
    let adapter = input().adapter;
    measured.push(60, true, 2000, -1000).unwrap();
    measured.push(30, false, 800, 400).unwrap();
    assert_eq!(measured.currents(adapter), (3000, 0));
    measured.push(10, true, 2600, 200).unwrap();
    assert_eq!(measured.currents(adapter), (1700, 460));
    let source = Input {
        measured,
        ..input()
    };
    assert_eq!(profile().prediction(0, 0, source).unwrap().current(10), 460);
    let before = measured;
    assert!(measured.push(u32::MAX, false, 0, 0).is_err());
    assert_eq!(measured, before);
    let mut extreme = Activity::default();
    extreme.push(u32::MAX, true, u32::MAX, i32::MIN).unwrap();
    assert_eq!(extreme.currents(adapter), (u32::MAX, 1 << 31));
}

#[test]
fn percent_fraction() {
    let history = History::default();
    let session = Session::new(40).unwrap();
    let calc = |from, to| {
        history
            .estimate(baseline(), power(), &session, from, to)
            .unwrap()
    };
    assert_eq!(calc(4000, 4100).seconds, 72);
    assert_eq!(calc(4025, 4075).seconds, 36);
    assert_eq!(calc(4075, 4125).seconds, 36);
    assert_eq!(calc(4250, 4450).seconds, 144);
    assert_eq!(
        calc(9900, 9950),
        Estimate {
            seconds: 36,
            max_ratio: 100
        }
    );
}

#[test]
fn slowed_and_scheduled() {
    let session = Session::new(10).unwrap();
    let history = History::default();
    let source = Input {
        vote_ua: 1_000_000,
        rest: Some(Rest {
            percent: 51,
            current_ma: 500,
            measured: Activity::default(),
        }),
        ..input()
    };
    let power = profile().prediction(0, 0, source).unwrap();
    assert_eq!(power.current(50), 1000);
    assert_eq!(power.current(51), 500);
    let eta = history
        .estimate(baseline(), power, &session, 5000, 5200)
        .unwrap();
    assert_eq!(
        eta,
        Estimate {
            seconds: 432,
            max_ratio: 400
        }
    );
    assert_eq!(eta.report(0), 432);
    assert_eq!(eta.report(400), 0);
    assert_eq!(eta.report(401), 432);
}

#[test]
fn observation() {
    let mut event = Session::new(10).unwrap();
    event.record(1000, 55, 400).unwrap();
    event.record(1050, 40, 404).unwrap();
    event.record(1100, 20, 450).unwrap();
    event.record(1030, 99, 403).unwrap();
    assert_eq!(
        event.point(10),
        Some(Bin {
            seconds: 60,
            charge_mah: 404
        })
    );
    assert_eq!(
        event.point(11),
        Some(Bin {
            seconds: 0,
            charge_mah: 450
        })
    );
    assert_eq!(event.point(101), None);
    event.record(1200, 31, 525).unwrap();
    event.record(1300, 99, 544).unwrap();
    assert!(event.record(10_001, 2, 1).is_err());
    let mut history = History::default();
    let calc = |start, end| {
        history
            .estimate(baseline(), power(), &event, start, end)
            .unwrap()
    };
    assert_eq!(
        calc(1000, 1300),
        Estimate {
            seconds: 190,
            max_ratio: 0
        }
    );
    assert_eq!(
        calc(1050, 1350),
        Estimate {
            seconds: 202,
            max_ratio: 100
        }
    );
    assert!(history.learn(baseline(), &event, &[]).is_err());
    assert!(history.learn(baseline(), &event, &[(1, power())]).is_err());
    assert!(
        history
            .learn(baseline(), &event, &[(0, power()), (0, power())])
            .is_err()
    );
    history.learn(baseline(), &event, &[(0, power())]).unwrap();
    assert_eq!(history.bins[10], Bin::default());
    assert_eq!(
        history.bins[11],
        Bin {
            charge_mah: 445,
            seconds: 57
        }
    );
    assert_eq!(
        history.bins[12],
        Bin {
            charge_mah: 502,
            seconds: 85
        }
    );
    assert_eq!(history.bins[13], Bin::default());
}
#[test]
fn learning_under_load() {
    let mut event = Session::new(96).unwrap();
    for percent in 96..=99 {
        event
            .record(percent * 100, 160, u32::from(percent) * 40 + 90)
            .unwrap();
    }
    let limited = profile()
        .prediction(
            0,
            0,
            Input {
                vote_ua: 500_000,
                ..input()
            },
        )
        .unwrap();
    let mut history = History::default();
    history
        .learn(baseline(), &event, &[(0, power()), (98, limited)])
        .unwrap();
    assert_eq!(
        history.bins[97],
        Bin {
            charge_mah: 3920,
            seconds: 86
        }
    );
    assert_eq!(
        history.bins[98],
        Bin {
            charge_mah: 3960,
            seconds: 0
        }
    );
    assert_eq!(history.bins[99].charge_mah, 4000);
    let mut overflow = Session::new(10).unwrap();
    overflow.record(1000, 0, 400).unwrap();
    overflow.record(1000, u32::MAX, 405).unwrap();
    assert_eq!(
        overflow.record(1100, 1, 440),
        Err(Invalid::Intervals.into())
    );
    assert_eq!(overflow.point(11), Some(Bin::default()));
}
proptest! {
    #[test]
    fn fractions(a in 0_u16..=10_000,b in 0_u16..=10_000){
        let estimate=History::default().estimate(baseline(),power(),&Session::new(0).unwrap(),a.min(b),b.max(a)).unwrap();
        prop_assert_eq!(estimate.seconds,u32::from(a.abs_diff(b))*72/100);
    }
    #[test]
    fn scaling(amperage in 1..=200u8,voltage in 10..=250u8,vote in 1..=5000u32,band in 0_usize..=1){
        let source=Input{adapter:Adapter{voltage,amperage},vote_ua:vote*1000,..input()};
        let point=profile().prediction(band,0,source).unwrap();
        let expected=(u32::from(amperage)*100*(u32::from(voltage)*10000/4000)*95/10000)
            .min(vote).min(if band==0{4000}else{1600});
        prop_assert_eq!(point.current(10),expected);
    }
    #[test]
    fn learning(elapsed:u32,charge:u32){
        let mut session=Session::new(30).unwrap();
        for n in 30u16..=33{session.record(n*100,elapsed,charge).unwrap();}
        let mut history=History::default();
        history.learn(baseline(),&session,&[(0,power())]).unwrap();
        if charge!=0 && elapsed!=0 {
            let expected=(elapsed/2+36).clamp(57,86);
            prop_assert_eq!(history.bins[31].seconds,expected);
            let cc=(charge/2+620).clamp(1200,1280);
            prop_assert_eq!(history.bins[31].charge_mah,cc);
        }else{
            prop_assert_eq!(history.bins[31],Bin::default());
        }
    }
}
