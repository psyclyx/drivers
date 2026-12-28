//! BCL revision 5: voltage trips, wide readings, peaks and recovery.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_bcl::{
    CurrentTrip, Error, Fault, Invalid, Reading, Unsupported,
    v5::{Chip, Monitor, Peaks, State, Table, current_code},
};
use qcom_bcl_model::{Injection, Model, v5};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::{PauseAfter, TargetBus};

const PAGE: Peripheral = Peripheral::new(7, 0x47).unwrap();
/// bcl,dynamic_vbat_data of bcl@4700 in PMIH010x and PMH0101.
const BATTERY: [(i32, [u32; 3]); 3] = [
    (-50, [3000, 3000, 2500]),
    (100, [2900, 2900, 2500]),
    (1000, [2800, 2800, 2500]),
];
const SUPPLY: [(i32, [u32; 3]); 3] = [
    (-50, [3050, 2700, 2300]),
    (100, [2950, 2700, 2300]),
    (1000, [2850, 2700, 2300]),
];

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(1000), f).expect("hung")
}
fn bus(chip: Chip) -> TargetBus {
    TargetBus::default().with(PAGE, v5(chip))
}
fn regs(b: &mut TargetBus, at: [u8; 6]) -> [u8; 6] {
    let m = b.target::<Model>(PAGE).unwrap();
    at.map(|r| m.reg(r))
}
/// Trips, current trips and enable.
const SETTINGS: [u8; 6] = [0x48, 0x49, 0x4a, 0x4b, 0x4d, 0x46];

#[test]
fn battery_monitor() {
    let s = sim();
    let mut b = bus(Chip::PMIH010X);
    let mut m = Monitor::new(PAGE, Chip::PMIH010X);
    assert_eq!(run(&s, m.sample(&mut b, &s)), Err(Invalid::State.into()));
    let before = regs(&mut b, SETTINGS);
    let d = run(&s, m.start(&mut b, &s)).unwrap();
    assert_eq!((d.revision, d.voltage), ((5, 1), true));
    let again = run(&s, m.start(&mut b, &s));
    assert_eq!(again, Err(Invalid::State.into()));
    let table = Table::new(Chip::PMIH010X, &BATTERY).unwrap();
    let trips = table.select(250);
    assert_eq!(trips, [2800, 2800, 2500]);
    run(&s, m.set_voltages(&mut b, &s, trips)).unwrap();
    for (which, ma) in [(CurrentTrip::High, 10_000), (CurrentTrip::Severe, 12_000)] {
        run(&s, m.set_current(&mut b, &s, which, ma)).unwrap();
    }
    assert_eq!(regs(&mut b, SETTINGS), [56, 22, 10, 63, 76, 0x80]);
    let model = b.target::<Model>(PAGE).unwrap();
    model.words(-100, 20_000, 2);
    let got = run(&s, m.sample(&mut b, &s)).unwrap();
    assert_eq!((got.levels, got.current), (2, Reading::Fresh(-100)));
    assert_eq!(got.voltage_mv, Reading::Fresh(3892));
    b.target::<Model>(PAGE).unwrap().words(0, 0x7fff, 0);
    let got = run(&s, m.sample(&mut b, &s)).unwrap();
    assert_eq!(got.current, Reading::Cached(-100));
    assert_eq!(got.voltage_mv, Reading::Cached(3892));
    let peaks = run(&s, m.peaks(&mut b, &s)).unwrap();
    let want = Peaks {
        max_current: 0x0201,
        voltage_at_max: 0x0403,
        min_voltage: 0x0605,
        current_at_min: -2,
        counts: [9, 10, 11],
    };
    assert_eq!(peaks, want);
    assert_eq!(b.target::<Model>(PAGE).unwrap().reg(0xa0), 0x80);
    run(&s, m.stop(&mut b, &s)).unwrap();
    assert_eq!(
        (m.state(), regs(&mut b, SETTINGS)),
        (State::Stopped, before)
    );
}
#[test]
fn supply_monitor() {
    let s = sim();
    let mut b = bus(Chip::PMH0101);
    let mut m = Monitor::new(PAGE, Chip::PMH0101);
    run(&s, m.start(&mut b, &s)).unwrap();
    let table = Table::new(Chip::PMH0101, &SUPPLY).unwrap();
    run(&s, m.set_voltages(&mut b, &s, table.select(-51))).unwrap();
    let got = regs(&mut b, [0x47, 0x49, 0x4a, 0x4b, 0x4c, 0x46]);
    assert_eq!(got[..3], [62, 48, 32]);
    // One byte wide: the high byte of the model is not read.
    b.target::<Model>(PAGE).unwrap().words(0x7ff, 0x7f4d, 0);
    let got = run(&s, m.sample(&mut b, &s)).unwrap();
    assert_eq!(got.voltage_mv, Reading::Fresh(3836));
    assert_eq!(got.current, Reading::Fresh(-1));
}
#[test]
fn rejected_settings() {
    let s = sim();
    let low = |chip, mv| Table::new(chip, &[(0, [3000, 3000, mv])]).is_ok();
    assert!(low(Chip::PMH0101, 1500) && !low(Chip::PMH0101, 1499));
    assert!(low(Chip::PMIH010X, 2250) && !low(Chip::PMIH010X, 2249));
    let twice = [BATTERY[0], BATTERY[0]];
    assert_eq!(
        Table::new(Chip::PMIH010X, &twice),
        Err(Invalid::Order.into())
    );
    assert_eq!(Table::new(Chip::PMIH010X, &[]), Err(Invalid::Order.into()));
    assert_eq!(current_code(40_001), Ok(255));
    assert_eq!(current_code(40_002), Err(Invalid::Current(40_002).into()));
    let mut b = bus(Chip::PMIH010X);
    b.target::<Model>(PAGE).unwrap().set(1, 4);
    let mut m = Monitor::new(PAGE, Chip::PMIH010X);
    let old = run(&s, m.start(&mut b, &s));
    assert_eq!(old, Err(Unsupported::Revision(4).into()));
    b.target::<Model>(PAGE).unwrap().set(1, 5);
    b.target::<Model>(PAGE).unwrap().set(0x0e, 0);
    run(&s, m.start(&mut b, &s)).unwrap();
    let got = run(&s, m.sample(&mut b, &s)).unwrap();
    assert_eq!(got.voltage_mv, Reading::Unavailable);
    let trips = BATTERY[0].1;
    for (fault, want) in [
        (Injection::Ignore(0x49), Error::from(Fault::Threshold)),
        (Injection::Fail(0x4a), Fault::Bus(Kind::Device).into()),
    ] {
        b.target::<Model>(PAGE).unwrap().inject(fault);
        assert_eq!(run(&s, m.set_voltages(&mut b, &s, trips)), Err(want));
        assert_eq!(m.state(), State::Failed);
        run(&s, m.set_voltages(&mut b, &s, trips)).unwrap();
        assert_eq!(m.state(), State::Running);
    }
}
/// Drop `peaks` and `stop` after each transfer and call them again.
#[test]
fn cancellation() {
    let s = sim();
    for op in 0..2 {
        let mut done = 0;
        for nth in 1..64 {
            let mut b = bus(Chip::PMIH010X);
            let before = regs(&mut b, SETTINGS);
            let mut m = Monitor::new(PAGE, Chip::PMIH010X);
            run(&s, m.start(&mut b, &s)).unwrap();
            run(&s, m.set_voltages(&mut b, &s, BATTERY[0].1)).unwrap();
            let mut paused = PauseAfter::new(b, nth);
            let finished = {
                let mut f = pin!(async {
                    if op == 0 {
                        m.peaks(&mut paused, &s).await.map(|_| ())
                    } else {
                        m.stop(&mut paused, &s).await
                    }
                });
                step(f.as_mut()) != Poll::Pending
            };
            let mut b = paused.into_inner();
            if finished {
                done = nth - 1;
                break;
            }
            if op == 0 {
                assert_eq!(run(&s, m.peaks(&mut b, &s)).unwrap().counts, [9, 10, 11]);
                assert_eq!(b.target::<Model>(PAGE).unwrap().reg(0xa0), 0x80);
            } else {
                run(&s, m.stop(&mut b, &s)).unwrap();
                assert_eq!(regs(&mut b, SETTINGS), before);
            }
        }
        assert_eq!(done, [4, 12][op]);
    }
}

fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(9, PAGE, 0, true);
    dev.secondary.attach(PAGE, v5(Chip::PMIH010X));
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 1), ArbConfig::canoe(1));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut m = Monitor::new(PAGE, Chip::PMIH010X);
            m.start(&mut arb, &s).await?;
            m.set_voltages(&mut arb, &s, BATTERY[1].1).await?;
            m.set_current(&mut arb, &s, CurrentTrip::High, 9000).await?;
            m.sample(&mut arb, &s).await?;
            m.peaks(&mut arb, &s).await?;
            m.stop(&mut arb, &s).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = walk(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn send() {
    let mut b = Arb::new(windows(&ZeroMmio), ArbConfig::HOLI);
    let mut m = Monitor::new(PAGE, Chip::PMIH010X);
    let f = m.start(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = m.set_voltages(&mut b, &NopHal, BATTERY[0].1);
    hw::testing::assert_send(&f);
    println!("trips {}", size_of_val(&f));
    drop(f);
    let f = m.stop(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}
proptest! {
    /// bcl_vbat_range_index.
    #[test]
    fn row(t in -400..1500i32) {
        let i = (0..2).find(|&i| t <= SUPPLY[i].0).unwrap_or(2);
        let table = Table::new(Chip::PMH0101, &SUPPLY).unwrap();
        prop_assert_eq!(table.select(t), SUPPLY[i].1);
    }
    /// The trip in the register is at most one step below the request.
    #[test]
    fn trip_codes(mv in 2250..=3600u32, trip in 0..3usize) {
        let code = Chip::PMIH010X.encode(trip, mv).unwrap();
        let (back, step) = if trip == 0 {
            (u32::from(code) * 49_827 / 1000, 50)
        } else {
            (2250 + 25 * u32::from(code), 25)
        };
        prop_assert!(back <= mv && mv - back <= step);
    }
}
