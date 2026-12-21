//! Temperature and capacity axes, including the PMIC handoff.
use proptest::prelude::*;
use qcom_qg::{
    Controller, Invalid, Origin,
    lut::{Capacity, Id, Ocv, Profile, Table, select},
};
use qcom_qg_model::{CONFIG, bus};
use sim::{DMA_BASE, FlatRegs, Sim};

const DEGREES: &[i16] = &[-10, 10];
const ROWS: &[u16] = &[10_000, 5000, 0];
const VOLTAGES: &[u16] = &[42000, 44000, 37000, 38000, 30000, 31000];
fn ocv() -> Ocv<'static> {
    Ocv::new(Table::new(DEGREES, ROWS, VOLTAGES).unwrap()).unwrap()
}

#[test]
fn resistance_selection() {
    let candidates = [
        Id {
            kohm: &[50, 100],
            age: 0,
        },
        Id {
            kohm: &[110],
            age: 1,
        },
        Id {
            kohm: &[110, 120],
            age: 2,
        },
        Id {
            kohm: &[115],
            age: 1,
        },
    ];
    assert_eq!(select(&candidates, 105_000, 10, None), Some(0));
    assert_eq!(select(&candidates, 106_000, 10, None), Some(1));
    assert_eq!(select(&candidates, 106_000, 10, Some(1)), Some(3));
    assert_eq!(select(&candidates, 106_000, 10, Some(3)), Some(0));
    assert_eq!(select(&candidates, 110_999, 0, Some(2)), Some(2));
    assert_eq!(select(&candidates, 45_000, 10, None), Some(0));
    assert_eq!(select(&candidates, 44_999, 10, None), None);
    assert_eq!(select(&candidates, 50_000, 101, None), None);
    assert_eq!(select(&[], 0, 100, None), None);
}

#[test]
fn reject_ambiguous_tables() {
    assert!(Capacity::new(&[], &[]).is_err());
    assert!(Capacity::new(&[0, 0], &[10, 11]).is_err());
    assert!(Capacity::new(&[0, 1], &[10]).is_err());
    assert!(Table::new(DEGREES, &[], &[]).is_err());
    assert!(Table::new(DEGREES, &[1, 2, 0], VOLTAGES).is_err());
    assert!(Table::new(DEGREES, &[10001, 1, 0], VOLTAGES).is_err());
    assert!(Table::new(&[10, 0], ROWS, VOLTAGES).is_err());
    assert!(Table::new(DEGREES, ROWS, &VOLTAGES[1..]).is_err());
    for data in [
        [40, 40, 20, 41, 10, 10],
        [40, 30, 20, 30, 10, 30],
        [40, 20, 35, 15, 30, 10],
        [40, 40, 20, 20, 0, 0],
    ] {
        let t = Table::new(DEGREES, ROWS, &data).unwrap();
        assert_eq!(Ocv::new(t).unwrap_err(), Invalid::Curve.into());
    }
    let single = Table::new(&[0], &[5000], &[100]).unwrap();
    assert_eq!(single.value(-30_000, 0), 100);
    assert!(Ocv::new(single).is_err());
}

#[test]
fn charge_voltage_and_endpoints() {
    let cap = Capacity::new(DEGREES, &[3000, 4000]).unwrap();
    assert_eq!(cap.nominal_uah(i32::MIN), 3_000_000);
    assert_eq!(cap.nominal_uah(-5950), 3_205_000);
    assert_eq!(cap.nominal_uah(i32::MAX), 4_000_000);
    let limits = Capacity::new(DEGREES, &[0, u16::MAX]).unwrap();
    assert_eq!(limits.nominal_uah(-11000), 100_000);
    assert_eq!(limits.nominal_uah(11000), 16_000_000);
    let v = ocv();
    assert_eq!(v.voltage_uv(0, 7500), 4_025_000);
    assert_eq!(v.slope(0, 5000), 11_000);
    assert_eq!(v.slope(0, 0), 14_000);
    assert_eq!(v.soc(0, 3_775_000), 5286);
    assert_eq!(v.percent(0, 3_775_099), 53);
    assert_eq!(v.soc(-10000, 3_775_000), 5750);
    assert_eq!(v.soc(0, 4_280_000), 9000);
    assert_eq!(v.soc(0, 3_100_000), 715);
    assert_eq!(v.soc(0, 0), 0);
    assert_eq!(v.soc(0, u32::MAX), 10_000);
}

#[test]
fn sleep_observation_to_fifo() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut gauge = Controller::new(CONFIG);
    h.run(gauge.start(&mut b, &h)).unwrap();
    assert!(h.run(gauge.events(&mut b, &h)).unwrap().good_ocv());
    let s = h.run(gauge.ocv(&mut b, &h, Origin::Sleep)).unwrap();
    let p = Profile {
        capacity: Capacity::new(DEGREES, &[3000, 4000]).unwrap(),
        voltage: ocv(),
    };
    let mut charge = p.seed(0, s.voltage_uv).unwrap();
    let start = p.voltage.soc(0, s.voltage_uv);
    assert_eq!(charge.soc(), start);
    assert_eq!(charge.remaining_uah(), 350 * u32::from(start));
    let fifo = h.run(gauge.fifo(&mut b, &h)).unwrap();
    charge.apply(&fifo);
    assert!(charge.soc() < start);
    let latest = h.run(gauge.latest(&mut b, &h)).unwrap();
    let pack = charge.pack(latest, 0).unwrap();
    assert_eq!(pack.soc(), charge.soc());
    assert_eq!(pack.current_ua, -i64::from(latest.current_ua));
}

proptest! {
    #[test]
    fn both_axes_stay_within_table(
        t in any::<i32>(), soc in any::<u16>(), uv in any::<u32>(), cells in any::<[u16;6]>()
    ){
        let table=Table::new(DEGREES,ROWS,&cells).unwrap();
        let value=table.value(t,soc);
        prop_assert!(value>=*cells.iter().min().unwrap() && value<=*cells.iter().max().unwrap());
        let v=ocv();
        prop_assert!((3_000_000..=4_400_000).contains(&v.voltage_uv(t,soc)));
        prop_assert!((1..=50_000).contains(&v.slope(t,soc)));
        prop_assert!(v.soc(t,uv)<=10_000);
    }
}

fn bounds() -> qcom_qg::boot::Limits<'static> {
    qcom_qg::boot::Limits {
        charging: ocv(),
        discharging: ocv(),
        cutoff_uv: 3_000_000,
        float_uv: 4_200_000,
        retention: qcom_qg::boot::Retention::LINUX,
    }
}
#[test]
fn suspend_record_on_restart() {
    use qcom_qg::{Record, Storage, boot::Source, soc, wire};
    use qcom_qg_model::{Gauge, PAGE, RECORD, SDAM};
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut storage = Storage::new(SDAM);
    let mut gauge = Controller::new(CONFIG);
    h.run(gauge.start(&mut b, &h)).unwrap();
    h.run(storage.store(&mut b, &h, RECORD)).unwrap();
    let r = h.run(storage.load(&mut b, &h)).unwrap().unwrap();
    let s7 = h.run(gauge.ocv(&mut b, &h, Origin::PowerOn)).unwrap();
    let cfg = bounds();
    let recent = Some((r, r.seconds + 360));
    let saved = cfg.estimate(s7, 4000, recent).unwrap();
    assert_eq!(saved.source, Source::Shutdown);
    assert_eq!((saved.percent, saved.voltage_uv), (r.percent, r.ocv));
    let tracker = soc::Tracker::new(soc::Config::new(cfg.cutoff_uv), saved.percent);
    assert!(tracker.is_ok());
    h.run(gauge.set_soc(&mut b, &h, saved.percent)).unwrap();
    assert_eq!(
        wire::monotonic(r.percent),
        Some(b.target::<Gauge>(PAGE).unwrap().regs[0xbf])
    );

    // Below freezing the six-degree limit applies even if only one
    // of the samples was cold. Two warm samples need no such test.
    assert_eq!(
        cfg.estimate(s7, 4100, recent).unwrap().source,
        Source::PowerOn
    );
    let warm = Record {
        temperature: 0,
        ..r
    };
    assert_eq!(
        cfg.estimate(s7, 32_000, Some((warm, r.seconds)))
            .unwrap()
            .source,
        Source::Shutdown
    );
    for t in [r.seconds - 1, r.seconds + 361] {
        assert_eq!(
            cfg.estimate(s7, 0, Some((r, t))).unwrap(),
            cfg.estimate(s7, 0, None).unwrap()
        );
    }
    let mut strict = cfg;
    strict.retention.difference = Some(1);
    assert_eq!(
        strict.estimate(s7, 0, recent).unwrap().source,
        Source::PowerOn
    );
    h.run(storage.invalidate(&mut b, &h)).unwrap();
    let missing = h
        .run(storage.load(&mut b, &h))
        .unwrap()
        .map(|record| (record, r.seconds));
    let initial = cfg.estimate(s7, 0, missing).unwrap();
    assert_eq!(initial.source, Source::PowerOn);
    assert_eq!(initial.voltage_uv, s7.voltage_uv);
}
#[test]
fn normalize_to_available_window() {
    let mut cfg = bounds();
    cfg.cutoff_uv = 3_140_000;
    cfg.float_uv = 4_100_000;
    // At -10 °C these endpoints are 10 and 90 percent.
    for (uv, percent) in [
        (3_000_000, 0),
        (3_140_000, 10),
        (3_700_000, 50),
        (3_710_000, 52),
        (4_100_000, 100),
        (4_450_000, 100),
    ] {
        let s7 = qcom_qg::Sample {
            voltage_uv: uv,
            current_ua: 0,
        };
        let est = cfg.estimate(s7, -10_000, None).unwrap();
        assert_eq!(est.percent, percent);
    }
    let mut sample = qcom_qg::Sample {
        voltage_uv: 0,
        current_ua: 0,
    };
    assert!(cfg.estimate(sample, 0, None).is_err());
    sample.voltage_uv = u32::MAX;
    assert_eq!(cfg.estimate(sample, 0, None).unwrap().voltage_uv, 5_000_000);
    cfg.float_uv = cfg.cutoff_uv;
    assert!(cfg.estimate(sample, 0, None).is_err());
}
