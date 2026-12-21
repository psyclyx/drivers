//! Capacity, cycle accounting and durable pack history.
use proptest::prelude::*;
use qcom_qg::{
    Invalid, Storage,
    learning::{Capacity, Config, Cycles, Reading},
    sdam::History,
    soc::{Power, Status},
};
use qcom_qg_model::{SDAM, Store, bus};
const ON: Power = Power {
    connected: true,
    status: Status::Charging,
    ..Power::UNPLUGGED
};
const DONE: Power = Power {
    status: Status::Full,
    done: true,
    ..ON
};

fn reading(battery_bp: u16, counter_bp: i32) -> Reading {
    Reading {
        battery_bp,
        counter_bp,
        temperature_mc: 25_000,
        current_ua: -500_000,
    }
}

#[test]
fn charge_buckets_use_rounding_and_strict_thresholds() {
    let mut h = History::default();
    let mut c = Cycles::default();
    // 6% rounds to 15, just under half a bucket. 7% rounds to 18.
    c.update(&mut h, 0, ON).unwrap();
    assert_eq!(c.update(&mut h, 6, DONE), Ok(false));
    assert_eq!(c.update(&mut h, 7, DONE), Ok(true));
    assert_eq!(h.cycles[0], 1);
    c.update(&mut h, 0, ON).unwrap();
    assert_eq!(c.update(&mut h, 10, DONE), Ok(false));
    assert_eq!(c.update(&mut h, 101, ON), Err(Invalid::Soc.into()));
    for percent in 0..=100 {
        c.update(&mut h, percent, ON).unwrap();
    }
    c.update(&mut h, 100, DONE).unwrap();
    assert_eq!(h.cycles, [1; 8]);
    assert_eq!(h.cycle_count(), 1);
    h.cycles.fill(u16::MAX);
    c.update(&mut h, 0, ON).unwrap();
    assert_eq!(c.update(&mut h, 8, DONE), Ok(false));
    assert_eq!(h.cycle_count(), u16::MAX);
}

fn cycle(end_counter: i32) -> Option<u32> {
    let mut b = Capacity::new(Config::LINUX, 4_000_000, &History::default()).unwrap();
    assert_eq!(b.update(ON, reading(1200, 0)), Ok(None));
    assert!(b.active());
    let outcome = b.update(DONE, reading(9900, end_counter)).unwrap();
    assert!(!b.active());
    outcome
}

#[test]
fn full_session_limits_and_counter_fraction() {
    assert_eq!(cycle(4999), None);
    assert_eq!(cycle(5000), Some(3_920_000));
    assert_eq!(cycle(8801), Some(4_000_400));
    assert_eq!(cycle(9400), Some(4_040_000));
    assert_eq!(cycle(10_000), Some(4_400_000));
}

#[test]
fn weighted_partial_updates_require_a_qualified_window() {
    for (last, expected) in [(4960, Some(4_039_936)), (4949, None)] {
        let mut b = Capacity::new(Config::WEIGHTED, 4_000_000, &History::default()).unwrap();
        b.update(ON, reading(4000, 1000)).unwrap();
        b.update(
            Power {
                status: Status::Idle,
                ..ON
            },
            reading(4070, 1200),
        )
        .unwrap();
        assert!(b.active());
        let result = b.update(Power::UNPLUGGED, reading(last, 3000)).unwrap();
        assert_eq!(result, expected);
        assert!(!b.active());
    }
}

#[test]
fn do_not_learn_across_temperature_current_or_removal_boundaries() {
    let mut b = Capacity::new(Config::LINUX, 4_000_000, &History::default()).unwrap();
    let start = reading(1500, 0);
    for skipped in [
        Reading {
            current_ua: -100_000,
            ..start
        },
        Reading {
            temperature_mc: 14_999,
            ..start
        },
        reading(1550, 0),
        reading(949, 0),
    ] {
        b.update(ON, skipped).unwrap();
        assert!(!b.active());
    }
    for stop in [
        ON,
        Power::UNPLUGGED,
        Power {
            status: Status::Idle,
            ..ON
        },
    ] {
        b.update(ON, start).unwrap();
        assert!(b.active());
        assert_eq!(b.update(ON, reading(10_001, 0)), Err(Invalid::Soc.into()));
        if stop == ON {
            b.update(
                ON,
                Reading {
                    temperature_mc: 50_001,
                    ..start
                },
            )
            .unwrap();
        } else {
            b.update(stop, reading(9600, 9000)).unwrap();
        }
        assert!(!b.active());
        assert_eq!(b.update(DONE, reading(9700, 9100)), Ok(None));
    }
    assert_eq!(b.learned_uah(), 4_000_000);
}

#[test]
fn retry_whole_history_without_replaying_the_charge() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut bus = bus();
    let mut store = Storage::new(SDAM);
    h.run(store.clear_pack(&mut bus, &h)).unwrap();
    let mut history = History {
        delta: [-24, 18],
        scale: [10_000, 10_200],
        age: 2,
        ..History::default()
    };
    let mut b = Capacity::new(Config::LINUX, 4_000_000, &history).unwrap();
    let mut cycles = Cycles::default();
    b.update(ON, reading(1200, 0)).unwrap();
    cycles.update(&mut history, 12, ON).unwrap();
    b.update(DONE, reading(9900, 8851)).unwrap();
    cycles.update(&mut history, 99, DONE).unwrap();
    assert_eq!(b.learned_uah(), 4_020_400);
    b.stage(&mut history);
    assert_eq!(history.learned_mah, 4020);
    assert_eq!(history.cycles[0], 1);
    bus.target::<Store>(SDAM).unwrap().fail = Some(0x68);
    assert!(h.run(store.store_history(&mut bus, &h, history)).is_err());
    assert!(h.run(store.history(&mut bus, &h)).is_err());
    bus.target::<Store>(SDAM).unwrap().fail = None;
    h.run(store.store_history(&mut bus, &h, history)).unwrap();
    let read = h.run(store.history(&mut bus, &h)).unwrap();
    assert_eq!(read, history);
    let restored = Capacity::new(Config::LINUX, 4_000_000, &read).unwrap();
    assert_eq!(restored.learned_uah(), 4_020_000);
    h.run(store.clear_pack(&mut bus, &h)).unwrap();
    let next = h.run(store.history(&mut bus, &h)).unwrap();
    assert_eq!(next, History::default());
    assert_eq!(
        Capacity::new(Config::LINUX, 4_000_000, &next)
            .unwrap()
            .learned_uah(),
        4_000_000
    );
}

proptest! {
    #[test]
    fn learned_values_fit_storage(first in any::<i32>(),last in any::<i32>(),nominal in 100_000u32..=10_000_000,retained in any::<u16>()){
        let mut hist=History{learned_mah:retained,..History::default()};
        let mut cap=Capacity::new(Config::LINUX,nominal,&hist).unwrap();
        prop_assert!(cap.learned_uah().abs_diff(nominal)<=nominal/2);
        cap.update(ON,reading(1000,first)).unwrap();
        cap.update(DONE,reading(9900,last)).unwrap();
        cap.stage(&mut hist);
        prop_assert!(hist.learned_mah>0);
        prop_assert_eq!(History::decode(hist.encode().unwrap()),Ok(hist));
    }
}
